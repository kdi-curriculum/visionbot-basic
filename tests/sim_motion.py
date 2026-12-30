"""CPython simulation of vbot.py logic (no robot needed).

Run: nice -n 10 python3 tests/sim_motion.py [test_name ...]

Fakes the motor driver, encoders and gyro with a rough physics model (static friction, dead zone, slip when
turning in place, robot inertia) and runs vbot.py on CPython asyncio with a virtual clock: time only moves
when every task sleeps (plus a fixed cost per I2C transfer), so results do not depend on the machine load.
The model only checks the logic (stop, replace, timeout, blocked wheel, gyro fault -> encoder); its numbers are
not used to tune the robot.
"""
import asyncio
import contextlib
import io
import math
import os
import random
import sys
import time
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

VT = [0.0]          # virtual time (s)
I2C_COST_S = 0.0004  # one I2C transfer on the robot (100 kHz driver bus) takes roughly this long


def sim_us():
    return int(VT[0] * 1e6)


class VirtualLoop(asyncio.SelectorEventLoop):
    def __init__(self):
        super().__init__()
        orig = self._selector.select

        def select(timeout=None):
            if timeout is not None and timeout > 0:
                VT[0] += timeout
            return orig(0)
        self._selector.select = select

    def time(self):
        return VT[0]


def i2c_cost(k=1.0):
    VT[0] += I2C_COST_S * k


time.ticks_us = sim_us
time.ticks_ms = lambda: sim_us() // 1000
time.ticks_diff = lambda a, b: a - b


def _advance_us(us):
    VT[0] += us / 1e6


time.sleep_us = _advance_us                       # blocking waits of the sensor code move the clock
time.sleep_ms = lambda ms: _advance_us(ms * 1000)


async def _sleep_ms(ms):
    await asyncio.sleep(ms / 1000)


asyncio.sleep_ms = _sleep_ms

TICKS = 1092       # encoder ticks per wheel revolution of the robot (measured 24/12)
LSB = 32.8


MPU_POWER_ON = {0x6B: 0x40, 0x1A: 0x00, 0x1B: 0x00}   # asleep, no filter, +-250 deg/s


class Plant:
    """Two wheels (driver index 0 = E1 = left, 1 = E2 = right, right mounted mirrored) and the robot body."""

    def __init__(self):
        self.t = sim_us()
        self.u = [0.0, 0.0]          # duty in driver frame
        self.brake = [False, False]
        self.th = [0.0, 0.0]         # motor angle in driver frame (deg)
        self.w = [0.0, 0.0]          # motor speed in driver frame (deg/s)
        self.stiction = [31.0, 29.0]
        self.kinetic = [20.0, 20.0]  # duty (%) lost to friction once the wheel turns fast
        # Stribeck friction (stick-slip, tests/sim_smooth.py): 0 = off; otherwise the friction falls from
        # `stiction` at rest to `kinetic` over this many deg/s, so a slow wheel needs more duty than a fast one
        self.stribeck_dps = 0.0
        # speed of a wheel turning backward / forward at the same duty (robot 21/12: in a turn in place the wheel
        # turning backward went 245-380 deg while the one turning forward went 500-530 deg)
        self.reverse_gain = 1.0
        # robot 21/12 (tests/sim_smooth.py plant 'robot'): 0 = each wheel alone with 0.06 s
        self.tau_lin = 0.0
        self.tau_yaw = 0.0
        self.tau_one = 0.0           # one wheel driven while the other stands (0: 0.06 s)
        self.rise_s = 0.0            # s: duty reaches full effect this long after switching on (0: at once)
        self.on_s = [0.0, 0.0]
        self.curve_a = None          # (left, right) deg/s per sqrt(% above kinetic); None: linear model
        self.delay_s = 0.0           # duty reaches the motor this late (driver MCU, I2C)
        self.pending = []
        # motor model fitted to the robot traces of 24/12 (tests/sim_drive.py), used instead of the two above when
        # `gain` is set: w' = (gain * (duty - friction) - w) / tau, the friction (`kinetic`, %) acting against the
        # motion; a standing wheel starts above `stiction`. brake() damps with tau_brake.
        self.gain = None             # (left, right) wheel deg/s per % duty
        self.tau = 0.25
        self.tau_brake = None        # None: as tau
        self.full = [1650.0, 1500.0]  # deg/s at 100% (left wheel ~10% faster, as measured 29/11)
        self.battery = 1.0
        self.blocked = [False, False]
        self.yaw_drift = (0.0, 0.0)  # deg of body yaw per cm, moving forward / backward (robot 21/12: about -0.4 / -1)
        self.heading = 0.0           # true robot heading, clockwise deg
        self.rot = 0.0               # true robot rate, clockwise deg/s
        self.lifted = False          # wheels off the table (tests/sim_debug.py): the body neither moves nor turns
        self.x = 0.0                 # cm, along the initial heading
        self.y = 0.0                 # cm, to the right
        self.turn_ratio = 2.4        # wheel deg per robot deg when turning in place (slip)
        self.bias = 37.0             # raw gyro bias (LSB)
        self.noise = 1.0             # raw LSB
        self.shake_until = 0
        self.sign = [1, -1]
        self.i2c_fail = False
        # power / cable faults (tests/sim_recovery.py)
        self.md_off_until = 0        # virtual us: the motor driver does not answer before this
        self.volts = None            # what battery() reads (None: 7.8 x battery)
        self.imu_off_until = 0       # virtual us: the MPU6050 does not answer before this
        self.imu_stuck = False       # the gyro returns one value whatever is written to it
        self.mpu = dict(MPU_POWER_ON)  # MPU6050 configuration registers
        # gripper (rnd/README.md 13/10: open ~2.0 s, close ~2.5 s at 60%, incl. ~0.5 s backlash). Sign as Thắng saw
        # it on the robot 24/12: - opens, + closes (on 13/10, on M4, + opened)
        self.out = {1: 0.0, 2: 0.0, 4: 0.0, 8: 0.0}   # duty on the M1..M4 outputs
        self.grip_port = 4           # output the gripper motor is plugged into (M3)
        self.grip_pos = 0.0          # 0 closed .. 1 open
        self.grip_dir = 0            # direction of the last motion (backlash when it changes)
        self.grip_slack = 0.0        # s of backlash still to take up
        self.grip_travel_s = 1.6     # full stroke at 60% duty
        self.grip_object = None      # closing stops here (an object between the jaws), e.g. 0.4

    def md_down(self):
        return self.i2c_fail or sim_us() < self.md_off_until

    def imu_power_cut(self):
        # a power glitch: the chip comes back asleep and unconfigured
        self.mpu = dict(MPU_POWER_ON)

    @property
    def grip_u(self):
        return self.out[self.grip_port]

    def step(self):
        now = sim_us()
        while now - self.t > 0:
            dt_us = min(1000, now - self.t)
            self.t += dt_us
            self._integrate(dt_us / 1e6)
            self._grip(dt_us / 1e6)

    def _grip(self, dt):
        u = self.grip_u
        if abs(u) < 25:
            return
        d = -1 if u > 0 else 1       # +1 = towards open
        if d != self.grip_dir:
            self.grip_dir = d
            self.grip_slack = 0.45
        if self.grip_slack > 0:
            self.grip_slack -= dt    # motor spins freely through the backlash
            return
        rate = (abs(u) - 20) / 40 / self.grip_travel_s * self.battery
        lo = self.grip_object if (d < 0 and self.grip_object is not None) else 0.0
        self.grip_pos = max(lo, min(1.0, self.grip_pos + d * rate * dt))

    def _integrate(self, dt):
        while self.pending and self.pending[0][0] <= self.t:   # duty sent delay_s ago reaches the motor now
            _, i, speed = self.pending.pop(0)
            self.u[i] = speed
        acc = [0.0, 0.0]
        free = [False, False]
        for i in range(2):
            u = self.u[i]
            if self.rise_s:
                # motor current builds up over rise_s after the duty goes from 0 to on (winding inductance)
                if u == 0:
                    self.on_s[i] = 0.0
                else:
                    self.on_s[i] += dt
                    u *= min(1.0, self.on_s[i] / self.rise_s)
            w = self.w[i]
            if self.blocked[i]:
                self.w[i] = 0.0
                continue
            if self.gain:
                self._linear_motor(i, u, w, dt)
                continue
            if self.brake[i]:
                acc[i] = (0 - w) / 0.01
            elif abs(u) < self.stiction[i] and abs(w) < 5:
                self.w[i] = 0.0
                continue
            elif u == 0:
                acc[i] = (0 - w) / 0.03  # 13/10: wheel coasts ~30 deg after power off
            else:
                kin = self.kinetic[i]
                if self.stribeck_dps > 0:
                    kin += (self.stiction[i] - kin) * math.exp(-abs(w) / self.stribeck_dps)
                if self.curve_a:
                    # robot 21/12: speed grows with the square root of the duty above the kinetic friction
                    # (29/11: 35% -> 690 deg/s, 40% -> 828; 21/12 trace: 30% -> about 250, 33% -> about 600)
                    target = math.copysign(self.curve_a[i] * math.sqrt(max(0.0, abs(u) - kin)) * self.battery, u)
                else:
                    target = math.copysign(max(0.0, abs(u) - kin) / 80 * self.full[i] * self.battery, u)
                if u * self.sign[i] < 0:
                    target *= self.reverse_gain   # wheel turning backward (robot frame)
                acc[i] = (target - w) / 0.06
                free[i] = True
        if self.tau_lin and free[0] and free[1]:
            # both wheels driven: the body couples them. Moving together (robot mass) responds with tau_lin,
            # turning against each other (yaw inertia) with tau_yaw, instead of 0.06 s for each wheel alone.
            a_l = acc[0] * self.sign[0]
            a_r = acc[1] * self.sign[1]
            c = (a_l + a_r) / 2 * 0.06 / self.tau_lin
            d = (a_l - a_r) / 2 * 0.06 / self.tau_yaw
            acc = [(c + d) * self.sign[0], (c - d) * self.sign[1]]
        elif self.tau_one and free[0] != free[1]:
            # one wheel driven, the other one stands: the driven wheel turns the body around the standing one
            i = 0 if free[0] else 1
            acc[i] *= 0.06 / self.tau_one
        for i in range(2):
            if acc[i]:
                w = self.w[i]
                nw = w + acc[i] * dt
                if (self.brake[i] or self.u[i] == 0) and nw * w < 0:
                    nw = 0.0
                self.w[i] = nw
            if not self.gain:
                self.th[i] += self.w[i] * dt
        if self.lifted:
            self.rot = 0.0
            return
        vl = self.w[0] * self.sign[0]
        vr = self.w[1] * self.sign[1]
        spin = abs(vl - vr) / (abs(vl) + abs(vr) + 1e-6)
        ratio = 1.794 + (self.turn_ratio - 1.794) * spin
        fwd = (vl + vr) / 2 * math.pi * 6.5 / 360  # cm/s
        rot_target = (vl - vr) / 2 / ratio
        # body yaw the wheels do not see (slip, caster drag), deg per cm travelled forward / backward
        rot_target += self.yaw_drift[0 if fwd >= 0 else 1] * abs(fwd)
        self.rot += (rot_target - self.rot) * min(1, dt / 0.08)
        self.heading += self.rot * dt
        h = math.radians(self.heading)
        self.x += fwd * math.cos(h) * dt
        self.y += fwd * math.sin(h) * dt

    def _linear_motor(self, i, u, w, dt):
        brake = self.brake[i]
        if brake:
            u = 0.0
        if abs(w) < 1.0 and abs(u) <= self.stiction[i]:
            self.w[i] = 0.0
        else:
            s = math.copysign(1.0, w if abs(w) >= 1.0 else u)
            gain = self.gain[i] * self.battery
            # battery: the same duty gives that fraction of the voltage, the friction stays
            target = gain * u - s * self.gain[i] * self.kinetic[i]
            tau = self.tau_brake if brake and self.tau_brake else self.tau
            nw = w + (target - w) * dt / tau
            if nw * w < 0 and abs(u) <= self.stiction[i]:
                nw = 0.0
            self.w[i] = nw
        self.th[i] += self.w[i] * dt

    def distance(self):
        return (self.th[0] * self.sign[0] + self.th[1] * self.sign[1]) / 2 * math.pi * 65 / 3600


PLANT = None


def _idx(mask):
    return [i for i, m in ((0, 16), (1, 32)) if mask & m]


class FakeDriver:
    def __init__(self):
        i2c_cost()
        if PLANT.md_down():
            raise RuntimeError('Motor driver not found')   # what vbot_mdv2.py raises

    def set_motors(self, mask, speed):
        i2c_cost()
        PLANT.step()
        if PLANT.md_down():
            raise OSError(5)
        speed = max(-100, min(100, int(speed)))
        for i in _idx(mask):
            PLANT.brake[i] = False
            if PLANT.delay_s:
                PLANT.pending.append((PLANT.t + int(PLANT.delay_s * 1e6), i, speed))
            else:
                PLANT.u[i] = speed
        for p in PLANT.out:
            if mask & p:
                PLANT.out[p] = speed

    def set_motors_fine(self, mask, duty):
        # like the driver register: duty x 10, M1/M2/E1/E2 only
        i2c_cost()
        PLANT.step()
        if PLANT.md_down():
            raise OSError(5)
        duty = round(max(-100.0, min(100.0, duty)) * 10) / 10
        for i in _idx(mask):
            PLANT.brake[i] = False
            if PLANT.delay_s:
                PLANT.pending.append((PLANT.t + int(PLANT.delay_s * 1e6), i, duty))
            else:
                PLANT.u[i] = duty

    def stop(self, mask=63):
        self.set_motors(mask, 0)

    def _stop_esp(self, mask):
        # M3/M4 pins on the ESP32 itself: works without the I2C bus (vbot_mdv2.py)
        if mask in (4, 8):
            PLANT.step()   # the motor ran until now
            PLANT.out[mask] = 0

    def battery(self):
        i2c_cost()
        if PLANT.md_down():
            raise OSError(19)
        return round(7.8 * PLANT.battery, 1) if PLANT.volts is None else PLANT.volts

    def brake(self, mask=63):
        i2c_cost()
        PLANT.step()
        PLANT.pending = [x for x in PLANT.pending if x[1] not in _idx(mask)]
        for i in _idx(mask):
            PLANT.u[i] = 0
            PLANT.brake[i] = True
        for p in PLANT.out:
            if mask & p:
                PLANT.out[p] = 0

    def get_encoder(self, motors=63):
        i2c_cost(2)
        PLANT.step()
        if PLANT.md_down():
            raise OSError(5)
        return [int(PLANT.th[0] * TICKS / 360), int(PLANT.th[1] * TICKS / 360)]


import fake_machine  # noqa: E402
fake_machine.install(sim_us, _advance_us, i2c_cost)

import vbot_imu as real_imu  # noqa: E402  (the real driver, on the fake register file below)


class ImuBus:
    def __init__(self, scl=None, sda=None, freq=400000):
        pass

    def writeto_mem(self, addr, reg, data):
        i2c_cost()
        if sim_us() < PLANT.imu_off_until:
            raise OSError(19)
        PLANT.mpu[reg] = data[0]


real_imu.SoftI2C = ImuBus


class FakeImu(real_imu.Mpu6050):
    # configuration goes through the real driver, the readings come from the model
    def gyro_z_raw(self):
        i2c_cost(0.3)
        PLANT.step()
        if sim_us() < PLANT.imu_off_until:
            raise OSError(19)
        if PLANT.imu_stuck or PLANT.mpu[0x6B] & 0x40:
            return 0
        noise = random.gauss(0, PLANT.noise)
        if sim_us() < PLANT.shake_until:
            noise += random.gauss(0, 200)
        return int(round(-PLANT.rot * LSB + PLANT.bias + noise))


sys.modules['vbot_mdv2'] = types.SimpleNamespace(MotorDriverV2=FakeDriver)
sys.modules['vbot_imu'] = types.SimpleNamespace(Mpu6050=FakeImu, GYRO_LSB_PER_DPS=LSB)
import vbot  # noqa: E402
import vbot_sensors  # noqa: E402

CONFIG_PATH = '/dev/shm/vbot_sim_config_%d.json' % os.getpid()


class Out(io.StringIO):
    def text(self):
        return self.getvalue()


def new_robot():
    global PLANT
    PLANT = Plant()
    random.seed(1)
    fake_machine.reset()
    vbot_sensors._i2c[0] = None
    vbot_sensors.CONFIG_PATH = CONFIG_PATH
    try:
        os.remove(CONFIG_PATH)
    except OSError:
        pass
    return vbot.VisionBot()


def wheel_still_max_ms(log, col):
    # longest time (ms) a wheel did not move by at least 1 deg, from robot.log samples
    worst = 0
    t_last = log[0][0]
    p_last = log[0][col]
    for row in log[1:]:
        if abs(row[col] - p_last) >= 1.0:
            t_last = row[0]
            p_last = row[col]
        worst = max(worst, row[0] - t_last)
    return worst


# ---------------------------------------------------------------- tests

async def t_setup_and_auto_init(out):
    r = new_robot()
    ok = await r.move_distance('forward', 10, 50)
    assert 'chưa có khối khởi tạo' in out.text(), out.text()
    assert ok and r._ready and r._gyro_ok
    assert abs(r._bias - PLANT.bias) < 1.0, r._bias


async def t_calib_restarts_when_moved(out):
    r = new_robot()
    PLANT.shake_until = sim_us() + 600_000
    await r.setup()
    assert 'robot bị động khi hiệu chỉnh' in out.text(), out.text()
    assert r._gyro_ok and abs(r._bias - PLANT.bias) < 1.0, r._bias


async def t_forward_30(out):
    r = new_robot()
    await r.setup()
    t = time.ticks_ms()
    ok = await r.move_distance('forward', 30, 50)
    el = time.ticks_ms() - t
    assert ok and r.last_result == 'done', r.last_result
    assert abs(PLANT.distance() - 30) < 1.0, PLANT.distance()
    assert abs(r.distance() - 30) < 1.0, r.distance()
    assert PLANT.u == [0, 0] and not r._moving
    return 'thật %.2f cm, %d ms' % (PLANT.distance(), el)


async def t_distance_measured_wheel(out):
    # the wheel measured on the robot 24/12 has 1092 ticks per revolution: 80 cm asked is 80 cm travelled
    # (PLANT.distance() is the true wheel angle; with TICKS_PER_REV = 1152 the robot would drive 84.4 cm)
    global TICKS
    old, TICKS = TICKS, 1092
    try:
        r = new_robot()
        await r.setup()
        ok = await r.move_distance('forward', 80, 30)
        assert ok and r.last_result == 'done', r.last_result
        assert abs(PLANT.distance() - 80) <= 1.0, PLANT.distance()
    finally:
        TICKS = old
    return 'thật %.2f cm' % PLANT.distance()


async def t_forward_100_heading_hold(out):
    r = new_robot()
    await r.setup()
    ok = await r.move_distance('forward', 100, 80)
    assert ok
    assert abs(PLANT.x - 100) < 1.0 and abs(PLANT.y) < 3.0, (PLANT.x, PLANT.y)
    assert abs(PLANT.heading) < 3.0, PLANT.heading
    return 'x %.2f cm, lệch ngang %.2f cm, hướng %.2f độ' % (PLANT.x, PLANT.y, PLANT.heading)


async def t_backward_20(out):
    r = new_robot()
    await r.setup()
    ok = await r.move_distance('backward', 20, 40)
    assert ok and abs(PLANT.distance() + 20) < 1.0, PLANT.distance()
    assert abs(r.distance() + 20) < 1.0


async def t_turns(out):
    r = new_robot()
    await r.setup()
    res = []
    for d, deg in (('right', 90), ('left', 180), ('right', 360), ('left', 90)):
        h0 = PLANT.heading
        t = time.ticks_ms()
        ok = await r.turn_angle(d, deg, 50)
        turned = PLANT.heading - h0
        want = deg if d == 'right' else -deg
        assert ok, r.last_result
        assert abs(turned - want) < 2.0, (d, deg, turned)
        res.append('%s %d: %.2f (%d ms)' % (d, deg, turned, time.ticks_ms() - t))
    assert abs(r.p['turn_ratio'] - PLANT.turn_ratio) < 0.3, r.p['turn_ratio']
    return '; '.join(res) + '; turn_ratio học được %.2f' % r.p['turn_ratio']


async def t_turn_speed_100_slows_down(out):
    r = new_robot()
    await r.setup()
    ok = await r.turn_angle('right', 90, 100)
    assert ok and abs(PLANT.heading - 90) < 2.0, PLANT.heading
    return 'hướng thật %.2f' % PLANT.heading


async def drive_hard(r, res):
    res['ok'] = await r.move_distance('forward', 100, 50)
    res['t'] = time.ticks_ms()


async def t_stop_from_other_task(out):
    r = new_robot()
    await r.setup()
    res = {}

    async def drive():
        res['ok'] = await r.move_distance('forward', 100, 50)
        res['t'] = time.ticks_ms()

    task = asyncio.create_task(drive())
    await asyncio.sleep_ms(600)
    t_stop = time.ticks_ms()
    await r.stop()
    stop_ms = time.ticks_ms() - t_stop
    await asyncio.sleep_ms(50)
    assert task.done() and res['ok'] is False, res
    # the robot slows down in its own loop first (soft_stop): the command and stop() end together, when it is braked
    assert abs(res['t'] - t_stop - stop_ms) < 60 and stop_ms < 1200, (res['t'] - t_stop, stop_ms)
    assert PLANT.u == [0, 0] and not any(PLANT.brake), (PLANT.u, PLANT.brake)  # brake, then release
    d = PLANT.distance()
    await asyncio.sleep_ms(500)
    assert abs(PLANT.distance() - d) < 0.3
    assert d < 60
    # soft_stop 0: the command is cut and braked at once, as before
    r = new_robot()
    r.p['soft_stop'] = 0
    await r.setup()
    res = {}
    task = asyncio.create_task(drive_hard(r, res))
    await asyncio.sleep_ms(600)
    t_stop = time.ticks_ms()
    await r.stop()
    await asyncio.sleep_ms(50)
    assert task.done() and res['ok'] is False and res['t'] - t_stop < 60, res
    assert PLANT.u == [0, 0] and PLANT.distance() < 50
    return 'dừng ở %.1f cm sau %d ms (phanh ngay: %.1f cm)' % (d, stop_ms, PLANT.distance())


async def t_new_command_replaces(out):
    r = new_robot()
    await r.setup()
    await r.move('forward', 50)
    await asyncio.sleep_ms(500)
    assert r._moving and PLANT.u[0] != 0
    a0 = r.angle()
    ok = await r.turn_angle('right', 90, 50)
    assert ok and abs(r.angle() - a0 - 90) < 2.0, (a0, r.angle())
    d = PLANT.distance()
    await asyncio.sleep_ms(600)
    assert abs(PLANT.distance() - d) < 0.3, 'forever loop still running'
    assert PLANT.u == [0, 0]
    # two waiting commands from two tasks: the second one wins, the first returns False
    res = {}

    async def a():
        res['a'] = await r.move_distance('forward', 100, 30)

    ta = asyncio.create_task(a())
    await asyncio.sleep_ms(300)
    res['b'] = await r.move_distance('backward', 5, 30)
    await asyncio.sleep_ms(20)
    assert ta.done() and res['a'] is False and res['b'] is True, res


async def t_timed(out):
    r = new_robot()
    await r.setup()
    t = time.ticks_ms()
    ok = await r.move_time('forward', 1, 50)
    el = time.ticks_ms() - t
    # the soft end (docs/step1-motion-core.md) slows down for about 0.6 s after the second: 1000 + 600 + brake
    assert ok and 1000 + 500 <= el < 1000 + 600 + 400, el
    assert PLANT.u == [0, 0]
    t = time.ticks_ms()
    ok = await r.move_time('left', 1, 30)
    assert ok and PLANT.heading < -20, PLANT.heading
    note = 'tới 1 s: %d ms, %.1f cm' % (el, PLANT.x)
    r = new_robot()
    r.p['soft_stop'] = 0     # the hard end as before: 150 ms brake
    await r.setup()
    t = time.ticks_ms()
    assert await r.move_time('forward', 1, 50)
    hard = time.ticks_ms() - t
    assert 1000 <= hard < 1300, hard
    return '%s (không giảm êm: %d ms)' % (note, hard)


def spy_speeds(r):
    # speed (0..100) each public command hands to its control loop
    seen = []
    run, turn, cont, spin = r._run_wheels, r._turn_gyro, r._continuous, r._spin_wheels
    k = vbot.DEG_S_PER_SPEED

    def run_wheels(gen, vl, vr, **kw):
        seen.append(abs(vl) / k)
        return run(gen, vl, vr, **kw)

    def turn_gyro(gen, s, deg, sp):
        seen.append(sp)
        return turn(gen, s, deg, sp)

    def continuous(vl, vr, hold):
        seen.append(abs(vl) / k)
        return cont(vl, vr, hold)

    def spin_wheels(gen, vl, vr, deg):
        seen.append(abs(vl or vr) / k)
        return spin(gen, vl, vr, deg)

    r._run_wheels, r._turn_gyro, r._continuous, r._spin_wheels = run_wheels, turn_gyro, continuous, spin_wheels
    return seen


async def four_moves(r, seen, *speed):
    del seen[:]
    assert await r.move_distance('forward', 5, *speed)
    assert await r.turn_angle('right', 30, *speed)
    assert await r.move_time('backward', 0.3, *speed)
    await r.move('forward', *speed)
    await asyncio.sleep_ms(200)
    await r.stop()
    return [round(v, 3) for v in seen]


async def t_set_speed(out):
    r = new_robot()
    await r.setup()
    seen = spy_speeds(r)
    got = await four_moves(r, seen)
    assert got == [50] * 4, 'default: %s' % got
    r.set_speed(30)
    got = await four_moves(r, seen)
    assert got == [30] * 4, 'set_speed(30): %s' % got
    got = await four_moves(r, seen, 70)
    assert got == [70] * 4, 'a speed in the call wins: %s' % got
    assert r.default_speed == 30, 'a speed in the call changed the set one: %s' % r.default_speed
    # turn_wheel() and set_wheels() keep their own speeds
    del seen[:]
    assert await r.turn_wheel('both', 'forward', 0.2)
    await r.set_wheels(80, 80)
    await r.stop()
    got = [round(v, 3) for v in seen]
    assert set(got[:-1]) == {30} and got[-1] == 80, got      # 30: turn_wheel's own default
    r.set_speed(60)
    del seen[:]
    assert await r.turn_wheel('both', 'forward', 0.2)
    assert {round(v, 3) for v in seen} == {30}, 'turn_wheel took the set speed: %s' % seen
    # same rules as a speed in a call: sign dropped, 0..100, not a number: 0 (no move)
    for given, want in ((-40, 40), (500, 100), ('20', 20), ('abc', 0), (None, 0)):
        r.set_speed(given)
        assert r.default_speed == want, (given, r.default_speed)
    x = PLANT.x
    assert await r.move_distance('forward', 30) and PLANT.x == x and PLANT.u == [0, 0]
    return 'mặc định 50; set_speed(30) cho 4 lệnh; tốc độ truyền thẳng thắng'


async def t_set_speed_next_command(out):
    # set_speed() from another task leaves the running command alone, also one still setting itself up
    r = new_robot()
    seen = spy_speeds(r)
    task = asyncio.create_task(r.move_time('forward', 0.5))      # not set up yet: the command calls setup()
    await asyncio.sleep_ms(100)
    r.set_speed(20)
    assert await task and [round(v, 3) for v in seen] == [50], seen
    await r.move('forward')
    await asyncio.sleep_ms(300)
    r.set_speed(90)
    target = r._cont
    await asyncio.sleep_ms(300)
    assert r._cont == target and round(abs(target[0]) / vbot.DEG_S_PER_SPEED, 3) == 20, (target, r._cont)
    await r.move('forward')                                       # the next command takes it
    assert round(abs(r._cont[0]) / vbot.DEG_S_PER_SPEED, 3) == 90, r._cont
    await r.stop()
    return 'đổi tốc độ không đổi lệnh đang chạy, lệnh kế tiếp nhận tốc độ mới'


async def t_wheels_and_stop(out):
    r = new_robot()
    await r.setup()
    await r.set_wheels(40, -40)
    await asyncio.sleep_ms(800)
    assert PLANT.heading > 30, PLANT.heading
    await r.set_wheels(0, 30)
    await asyncio.sleep_ms(600)
    assert abs(PLANT.w[0]) < 50 and abs(PLANT.w[1]) > 100, PLANT.w
    await r.stop()
    assert PLANT.u == [0, 0] and not r._moving
    await r.set_wheels(-250, 300)  # clamped to -100..100
    await asyncio.sleep_ms(50)
    await r.stop()


async def t_low_speed(out):
    r = new_robot()
    await r.setup()
    worst = []
    for sp in (1, 2):
        r.log = []
        ok = await r.move_time('forward', 4, sp)
        assert ok
        wl = wheel_still_max_ms(r.log, 1)
        wr = wheel_still_max_ms(r.log, 2)
        worst.append('tốc độ %d: trái đứng tối đa %d ms, phải %d ms, %.2f cm' % (sp, wl, wr, r.distance()))
        assert wl < 1000 and wr < 1000, worst[-1]
        r.reset_distance_angle()
    r.log = []
    PLANT.battery = 0.8
    await r.move_time('forward', 2, 10)
    v = r.distance() / 2
    want = 10 * 12 * math.pi * 6.5 / 360
    assert abs(v - want) / want < 0.2, (v, want)
    worst.append('tốc độ 10, pin 80%%: %.2f cm/s (đặt %.2f)' % (v, want))
    return '; '.join(worst)


async def t_smooth_low_speed(out):
    # stick-slip plant (Stribeck friction, tests/sim_smooth.py has the full table): at speed 1 and 2 the wheels
    # move in regular steps without long stands, at speed 50 the heading does not wobble (before 22/12, with the
    # relay boost: stands of 700-950 ms at speed 1, heading wobble 4.9-7.4 deg peak to peak at speed 50)
    res = []
    for low in (False, True):
        for sp, sec in ((1, 4), (2, 4), (50, 1.5)):
            r = new_robot()
            PLANT.stribeck_dps = 40.0
            if low:
                PLANT.battery = 0.75
                PLANT.stiction = [36.0, 34.0]
            await r.setup()
            rows = []
            t0 = time.ticks_ms()
            orig = r._drive

            def drive(l, rr, orig=orig, rows=rows, t0=t0, r=r):
                orig(l, rr)
                rows.append((time.ticks_ms() - t0, r.left.pos, r.right.pos, PLANT.heading))

            r._drive = drive
            r.log = []
            ok = await r.move_time('forward', sec, sp)
            assert ok, r.last_result
            steady = [row for row in rows if 600 <= row[0] < sec * 1000]   # the run, not the soft end after it
            name = '%s tốc độ %d' % ('pin yếu' if low else 'pin đầy', sp)
            if sp <= 2:
                wl = wheel_still_max_ms(steady, 1)
                wr = wheel_still_max_ms(steady, 2)
                bench = max(wheel_still_max_ms(r.log, 1), wheel_still_max_ms(r.log, 2))
                assert wl < 400 and wr < 400 and bench < 500, (name, wl, wr, bench)
                res.append('%s: đứng tối đa %d/%d ms (bench %d)' % (name, wl, wr, bench))
            else:
                n = len(steady)
                mt = sum(row[0] for row in steady) / n
                mh = sum(row[3] for row in steady) / n
                k = sum((row[0] - mt) * (row[3] - mh) for row in steady) / sum((row[0] - mt) ** 2 for row in steady)
                rest = [row[3] - mh - k * (row[0] - mt) for row in steady]
                wob = max(rest) - min(rest)
                assert wob < 1.5, (name, wob)
                res.append('%s: hướng lắc %.2f độ' % (name, wob))
            for task in asyncio.all_tasks():
                if task is not asyncio.current_task():
                    task.cancel()
            await asyncio.sleep(0.01)
    return '; '.join(res)


async def t_blocked_wheel(out):
    r = new_robot()
    await r.setup()
    PLANT.blocked[0] = True
    t = time.ticks_ms()
    ok = await r.move_distance('forward', 30, 50)
    el = time.ticks_ms() - t
    assert not ok and r.last_result == 'blocked_left', r.last_result
    assert 'bánh trái bị chặn' in out.text()
    assert 2000 <= el < 3500, el
    assert PLANT.u == [0, 0]
    PLANT.blocked[0] = False
    PLANT.blocked[1] = True  # one wheel blocked in a turn: since 22/12 the wheels are synced, so the turn stops
    h0 = PLANT.heading
    ok = await r.turn_angle('right', 90, 50)
    assert (ok and abs(PLANT.heading - h0 - 90) < 2) or r.last_result in ('inexact', 'blocked_right'), (
        r.last_result, PLANT.heading - h0)
    PLANT.blocked[0] = True
    ok = await r.turn_angle('right', 90, 50)
    assert not ok and r.last_result.startswith('blocked'), r.last_result
    return 'dừng sau %d ms' % el


async def t_gyro_fault(out):
    res = []
    for kind in ('frozen', 'jumpy', 'weak'):
        r = new_robot()
        await r.setup()
        await r.turn_angle('right', 90, 50)   # learns the turn ratio
        await r.turn_angle('left', 90, 50)
        r.simulate_gyro_fault(kind)
        h0 = PLANT.heading
        ok = await r.turn_angle('right', 90, 50)
        turned = PLANT.heading - h0
        assert ok, (kind, r.last_result)
        want = {'frozen': 'cảm biến góc hỏng (số đọc không cập nhật)', 'jumpy': 'cảm biến góc hỏng (số đọc nhảy',
                'weak': 'cảm biến góc lệch xa góc tính từ encoder'}[kind]
        assert not r._gyro_ok and want in out.text(), (kind, out.text()[-300:])
        assert r._gyro_soft == (kind == 'weak'), kind  # weak: soft fault, the next command tries the gyro again
        assert abs(turned - 90) < 10, (kind, turned)
        h1 = PLANT.heading
        ok = await r.turn_angle('left', 90, 50)
        assert ok and abs((PLANT.heading - h1) + 90) < 10, (kind, PLANT.heading - h1)
        assert abs(r.angle() - (PLANT.heading - 0)) < 15, (r.angle(), PLANT.heading)
        res.append('%s: %.1f độ' % (kind, turned))
    # no gyro at all on setup
    r = new_robot()
    vbot.Mpu6050 = _raise_oserror
    try:
        ok = await r.turn_angle('right', 90, 50)
    finally:
        vbot.Mpu6050 = FakeImu
    assert ok and not r._gyro_ok and 'không thấy cảm biến góc' in out.text()
    res.append('không có gyro: %.1f độ (bù trượt mặc định 2,74, mô hình 2,4)' % PLANT.heading)
    return '; '.join(res)


def _raise_oserror():
    raise OSError(19)


async def t_slip_is_not_gyro_fault(out):
    # 21/12 on the robot: backing into an object and a turn with the gripper rubbing a box switched the gyro off
    # until setup(). Wheel slip is not a gyro fault: straight runs trust the gyro, a turn that disagrees with the
    # encoders finishes on the encoders and the next command uses the gyro again.
    r = new_robot()
    await r.setup()
    PLANT.yaw_drift = (0.0, -3.0)      # the body turns 3 deg per cm backing up, the wheels do not see it
    ok = await r.move_distance('backward', 20, 30)
    assert r._gyro_ok and 'cảm biến góc' not in out.text(), out.text()
    PLANT.yaw_drift = (0.0, 0.0)
    PLANT.turn_ratio = 12.0            # wheels spin, the body hardly turns (collision)
    ok = await r.turn_angle('right', 90, 50)
    assert not r._gyro_ok and r._gyro_soft and 'lệch xa' in out.text(), (r._gyro_ok, out.text())
    PLANT.turn_ratio = 2.4
    h0 = PLANT.heading
    ok = await r.turn_angle('left', 90, 50)
    assert ok and r._gyro_ok and abs(PLANT.heading - h0 + 90) < 2.0, (ok, r._gyro_ok, PLANT.heading - h0)
    return 'lùi trượt 3 độ/cm: gyro vẫn dùng; quay bị kẹt: lệnh sau quay %.1f độ bằng gyro' % (PLANT.heading - h0)


async def t_heading_hold_drift(out):
    # 21/12 robot: backing up, the body turned about 1 deg per cm the wheels did not see (forward about 0.4).
    # Before 22/12 (integral limit 5, kh_i 2, kh_max 30) back 20 cm at speed 10 ended 9.5 deg off on this model.
    res = []
    for d, cm, sp, lim in (('backward', 20, 10, 4.0), ('forward', 20, 10, 4.0)):
        r = new_robot()
        PLANT.yaw_drift = (-0.4, -1.0)
        await r.setup()
        ok = await r.move_distance(d, cm, sp)
        assert ok and abs(PLANT.heading) < lim, (d, cm, sp, PLANT.heading)
        res.append('%s %d tốc độ %d: %.1f độ' % (d, cm, sp, PLANT.heading))
        for task in asyncio.all_tasks():
            if task is not asyncio.current_task():
                task.cancel()
        await asyncio.sleep(0.01)
    return '; '.join(res)


async def t_turn_axle_stays(out):
    # 21/12 robot: in a turn in place the wheel turning backward went half as far as the other, the axle moved
    # 4-8 cm per 180 deg. Since 22/12 both wheels share one progress (turn_sync). Model: backward half speed.
    res = []
    for d, deg in (('right', 180), ('left', 180), ('right', 360)):
        r = new_robot()
        PLANT.reverse_gain = 0.5
        await r.setup()
        ok = await r.turn_angle(d, deg, 50)
        moved = math.hypot(PLANT.x, PLANT.y)
        assert ok and moved < 1.0, (d, deg, PLANT.x, PLANT.y)
        res.append('%s %d: trục lệch %.1f cm' % (d, deg, moved))
        for task in asyncio.all_tasks():
            if task is not asyncio.current_task():
                task.cancel()
        await asyncio.sleep(0.01)
    return '; '.join(res)


async def t_clamp_and_abs(out):
    r = new_robot()
    await r.setup()
    assert r._speed(-50) == 50 and r._speed(150) == 100 and r._speed('x') == 0
    ok = await r.move_distance('forward', -10, -50)
    assert ok and abs(PLANT.distance() - 10) < 1.0, PLANT.distance()
    ok = await r.turn_angle('left', -90, 150)
    assert ok and abs(PLANT.heading + 90) < 2, PLANT.heading
    assert await r.move_distance('forward', 10, 0) is True and abs(PLANT.distance() - 10) < 1.0
    try:
        await r.move_distance('left', 10, 50)
        raise AssertionError('direction not checked')
    except ValueError:
        pass


async def t_readings(out):
    r = new_robot()
    await r.setup()
    await r.move_distance('forward', 20, 50)
    await r.turn_angle('right', 90, 50)
    assert abs(r.distance() - 20) < 1.0 and abs(r.angle() - 90) < 2.0, (r.distance(), r.angle())
    r.reset_distance_angle()
    assert r.distance() == 0 and r.angle() == 0
    await r.move_distance('backward', 10, 50)
    assert abs(r.distance() + 10) < 1.0
    # heading is kept while idle (bias tracking does not eat a real heading)
    a = r.angle()
    await asyncio.sleep_ms(3000)
    assert abs(r.angle() - a) < 0.5, (a, r.angle())


async def t_square_closes(out):
    r = new_robot()
    await r.setup()
    for _ in range(4):
        await r.move_distance('forward', 30, 50)
        await r.turn_angle('right', 90, 50)
    assert abs(PLANT.x) < 3 and abs(PLANT.y) < 3, (PLANT.x, PLANT.y)
    h = (PLANT.heading + 180) % 360 - 180
    assert abs(h) < 2, PLANT.heading
    return 'về lệch (%.2f; %.2f) cm, hướng %.2f độ' % (PLANT.x, PLANT.y, h)


async def t_i2c_lost(out):
    r = new_robot()
    await r.setup()
    task = asyncio.create_task(r.move_distance('forward', 100, 50))
    await asyncio.sleep_ms(300)
    PLANT.i2c_fail = True
    await asyncio.sleep_ms(500)
    PLANT.i2c_fail = False
    await asyncio.sleep_ms(400)
    assert task.done(), 'command did not end after losing the driver'
    assert 'mất kết nối' in out.text() or r.last_result in ('i2c', 'error'), r.last_result


async def t_low_battery(out):
    # weak battery: less speed per duty and heavier start (Q18: same limits as a full battery)
    r = new_robot()
    PLANT.battery = 0.75
    PLANT.stiction = [36.0, 34.0]
    await r.setup()
    ok = await r.move_distance('forward', 30, 50)
    d30 = PLANT.distance()
    assert ok and abs(d30 - 30) < 1.0, d30
    h0 = PLANT.heading
    ok = await r.turn_angle('right', 90, 50)
    t90 = PLANT.heading - h0
    assert ok and abs(t90 - 90) < 2.0, t90
    r.log = []
    ok = await r.move_time('forward', 4, 1)
    wl = wheel_still_max_ms(r.log, 1)
    wr = wheel_still_max_ms(r.log, 2)
    assert wl < 1000 and wr < 1000, (wl, wr)
    return '30 cm: %.2f; quay 90: %.2f; tốc độ 1 đứng tối đa %d/%d ms' % (d30, t90, wl, wr)


async def t_repeated_continuous(out):
    # move() / set_wheels() called again and again in a loop (line following) must not restart from 0
    res = []
    dist = {}
    for period in (None, 25, 100):
        r = new_robot()
        await r.setup()
        d0 = PLANT.distance()
        t0 = time.ticks_ms()
        if period is None:
            await r.move('forward', 50)
            await asyncio.sleep_ms(2000)
        else:
            while time.ticks_ms() - t0 < 2000:
                await r.move('forward', 50)
                await asyncio.sleep_ms(period)
        dist[period] = PLANT.distance() - d0
        assert abs(PLANT.y) < 1.0 and abs(PLANT.heading) < 2.0, (period, PLANT.y, PLANT.heading)
        await r.stop()
    for period in (25, 100):
        assert dist[period] > 0.95 * dist[None], dist
    res.append('tới 50 trong 2 s: một lần %.1f cm, gọi mỗi 25 ms %.1f cm' % (dist[None], dist[25]))
    # line following style: alternate wheel speeds every 50 ms
    r = new_robot()
    await r.setup()
    d0 = PLANT.distance()
    t0 = time.ticks_ms()
    k = 0
    while time.ticks_ms() - t0 < 2000:
        k += 1
        await (r.set_wheels(50, 30) if k % 2 else r.set_wheels(30, 50))
        await asyncio.sleep_ms(50)
    d = PLANT.distance() - d0
    assert d > 0.6 * dist[None], d
    res.append('set_wheels xen kẽ mỗi 50 ms %.1f cm' % d)
    # forward / turn left alternating (Rover-style line follow) keeps moving and the loop does not restart
    gen = r._gen
    await r.move('forward', 40)
    for _ in range(20):
        await r.move('left', 40)
        await asyncio.sleep_ms(40)
        await r.move('forward', 40)
        await asyncio.sleep_ms(40)
    assert r._gen == gen, 'a new control task was started'
    await r.stop()
    await asyncio.sleep_ms(300)
    assert PLANT.u == [0, 0] and abs(PLANT.w[0]) < 1
    return '; '.join(res)


async def t_i2c_write_error(out):
    # one failed I2C write must end the command (False), never raise into the student's program
    r = new_robot()
    await r.setup()
    orig = FakeDriver.set_motors
    orig_fine = FakeDriver.set_motors_fine
    calls = [0]

    def wrap(f):
        def flaky(self, mask, speed):
            calls[0] += 1
            if calls[0] == 30:
                raise OSError(19)
            return f(self, mask, speed)
        return flaky

    FakeDriver.set_motors = wrap(orig)
    FakeDriver.set_motors_fine = wrap(orig_fine)
    try:
        ok = await r.move_distance('forward', 30, 50)
        calls[0] = 0
        ok2 = await r.turn_angle('right', 90, 50)
    finally:
        FakeDriver.set_motors = orig
        FakeDriver.set_motors_fine = orig_fine
    assert ok is False and ok2 is False and r.last_result == 'i2c', (ok, ok2, r.last_result)
    assert 'lỗi kết nối' in out.text()
    assert await r.move_distance('forward', 10, 50)


async def t_restart_without_reset(out):
    # the app runs the program again without a reset: the old gyro task is gone, setup() must start a new one
    r = new_robot()
    await r.setup()
    r._bg.cancel()
    await asyncio.sleep_ms(700)
    await r.setup()
    beat = r._bg_beat
    await asyncio.sleep_ms(100)
    assert r._bg_beat != beat, 'no gyro task after the second setup()'
    ok = await r.turn_angle('right', 90, 50)
    assert ok and abs(r.angle() - 90) < 3, r.angle()


TESTS = [t_setup_and_auto_init, t_calib_restarts_when_moved, t_forward_30, t_distance_measured_wheel,
         t_forward_100_heading_hold, t_backward_20,
         t_turns, t_turn_speed_100_slows_down, t_stop_from_other_task, t_new_command_replaces, t_timed,
         t_set_speed, t_set_speed_next_command, t_wheels_and_stop, t_low_speed, t_smooth_low_speed, t_blocked_wheel, t_gyro_fault, t_slip_is_not_gyro_fault,
         t_heading_hold_drift, t_turn_axle_stays, t_clamp_and_abs, t_readings,
         t_square_closes, t_i2c_lost, t_low_battery, t_repeated_continuous, t_i2c_write_error, t_restart_without_reset]


async def run_all(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        out = Out()
        t0 = time.monotonic()
        try:
            with contextlib.redirect_stdout(out):
                note = await asyncio.wait_for(t(out), 120)
            print('PASS %-30s %5.1f s  %s' % (t.__name__, time.monotonic() - t0, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-30s %r' % (t.__name__, e))
            print('     log:', out.text().strip().replace('\n', ' | ')[:600])
        # let background tasks of this robot die with it
        for task in asyncio.all_tasks():
            if task is not asyncio.current_task():
                task.cancel()
        await asyncio.sleep(0.01)
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    loop = VirtualLoop()
    asyncio.set_event_loop(loop)
    sys.exit(1 if loop.run_until_complete(run_all(sys.argv[1:])) else 0)

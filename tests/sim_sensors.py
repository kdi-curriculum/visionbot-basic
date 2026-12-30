"""CPython simulation of the step 2 logic: gripper, line, ultrasonic, colour (no robot needed).

Run: nice -n 10 python3 tests/sim_sensors.py [test_name ...]

Uses the virtual clock, wheel and gyro model of tests/sim_motion.py, plus a gripper model (lead screw with
backlash) and fake sensors (tests/fake_machine.py). Checks the logic only: the gripper seconds and the sensor
thresholds still have to be measured on the robot (tools/run_tests.py --step 2).
"""
import asyncio
import contextlib
import importlib.util
import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_motion as S  # noqa: E402  (patches time/asyncio, fakes driver, gyro, machine)
import fake_machine as F  # noqa: E402

vbot = S.vbot
VS = S.vbot_sensors
EXCLUDED = {12, 11, 6, 7, 0, 45, 36, 37, 5, 4, 13, 14}


def ms():
    return time.ticks_ms()


# ---------------------------------------------------------------- gripper

@contextlib.contextmanager
def motor_runs():
    # every run of an M1..M4 output, seen at the driver: [port, duty, on (ms), time it was on (ms) or None]
    runs = []
    orig = S.FakeDriver.set_motors

    def spy(self, mask, speed):
        res = orig(self, mask, speed)
        if speed and mask < 16:
            runs.append([mask, speed, ms(), None])
        elif not speed:
            for run in runs:
                if run[3] is None and mask & run[0]:
                    run[3] = ms() - run[2]
        return res

    S.FakeDriver.set_motors = spy
    try:
        yield runs
    finally:
        S.FakeDriver.set_motors = orig


def opened():
    return S.PLANT.grip_pos > 0.9


def closed():
    return S.PLANT.grip_pos < 0.05


def ran(run, duty, run_ms):
    # one run of M3 with this duty that lasted run_ms, then off
    assert run[:2] == [vbot.M3, duty] and run[3] is not None and run_ms <= run[3] <= run_ms + 30, (run, run_ms)


async def t_grip_runs_for_seconds(out):
    for ready in (False, True):
        r = S.new_robot()
        if ready:
            await r.setup()
        for seconds in (0.5, 1, '2.5', 3.25):
            run_ms = int(float(seconds) * 1000)
            with motor_runs() as runs:
                assert await r.gripper('open', seconds) is True
                assert S.PLANT.grip_u == 0 and r.last_result == 'done' and not r._moving, (r.last_result, r._moving)
                assert await r.gripper('close', seconds) is True
            assert len(runs) == 2, runs
            ran(runs[0], -60, run_ms)
            ran(runs[1], 60, run_ms)
            assert run_ms <= r.grip_ms <= run_ms + 30 and S.PLANT.grip_u == 0, (run_ms, r.grip_ms)
    assert 'càng' not in out.text(), out.text()
    return '0,5 / 1 / 2,5 / 3,25 giây: đúng số giây rồi tắt'


async def t_grip_default_2_seconds(out):
    r = S.new_robot()
    await r.setup()
    with motor_runs() as runs:
        assert await r.gripper('open') and opened()
        assert await r.gripper('close') and closed()
    ran(runs[0], -60, 2000)
    ran(runs[1], 60, 2000)
    return 'không ghi số giây: 2 giây'


async def t_grip_five_seconds_most(out):
    r = S.new_robot()
    with motor_runs() as runs:
        for seconds in (5, 5.001, 60, float('inf')):
            assert await r.gripper('open', seconds)
    assert len(runs) == 4, runs
    for run in runs:
        ran(run, -60, 5000)
    assert S.PLANT.grip_u == 0
    return '5, 5,001, 60, vô cực: 5 giây'


async def t_grip_zero_negative_not_a_number(out):
    r = S.new_robot()
    with motor_runs() as runs:
        for seconds in (0, -1, -0.5, float('nan'), float('-inf'), '', 'abc', None, [2]):
            assert await r.gripper('open', seconds) is True, seconds
    assert not runs and r._md is None, (runs, r._md)
    assert out.text().count('số giây của càng phải là số') == 4, out.text()
    # nothing runs, so a running command goes on
    await r.setup()
    await r.move('forward', 40)
    await asyncio.sleep_ms(500)
    await r.gripper('close', 0)
    await asyncio.sleep_ms(200)
    assert r._moving and abs(S.PLANT.w[0]) > 100, S.PLANT.w
    await r.stop()
    return '0, số âm, không phải số: không chạy động cơ, không lỗi'


async def t_grip_same_command_runs_full(out):
    r = S.new_robot()
    await r.setup()
    with motor_runs() as runs:
        for action in ('open', 'open', 'close', 'close'):
            assert await r.gripper(action, 2)
    assert len(runs) == 4, runs
    for run, duty in zip(runs, (-60, -60, 60, 60)):
        ran(run, duty, 2000)
    return 'gọi lại "mở", "đóng": chạy đủ 2 giây'


async def t_grip_holds_object(out):
    r = S.new_robot()
    await r.setup()
    await r.gripper('open')
    S.PLANT.grip_object = 0.4
    with motor_runs() as runs:
        assert await r.gripper('close', 3)
    ran(runs[0], 60, 3000)   # pushes against the object until the time is up
    assert abs(S.PLANT.grip_pos - 0.4) < 1e-9 and S.PLANT.grip_u == 0, S.PLANT.grip_pos


async def t_grip_stops_wheels_first(out):
    r = S.new_robot()
    await r.setup()
    seen = []
    orig = S.FakeDriver.set_motors

    def spy(self, mask, speed):
        if mask & S.PLANT.grip_port and speed:
            seen.append((abs(S.PLANT.w[0]), abs(S.PLANT.w[1]), list(S.PLANT.u)))
        return orig(self, mask, speed)

    S.FakeDriver.set_motors = spy
    try:
        await r.move('forward', 60)
        await asyncio.sleep_ms(700)
        assert abs(S.PLANT.w[0]) > 100
        ok = await r.gripper('open')
    finally:
        S.FakeDriver.set_motors = orig
    assert ok and seen, seen
    wl, wr, u = seen[0]
    assert wl < 5 and wr < 5 and u == [0, 0], seen[0]
    await asyncio.sleep_ms(500)
    assert abs(S.PLANT.w[0]) < 1 and S.PLANT.u == [0, 0], 'the old move() task drove the wheels again'
    return 'bánh còn %.1f/%.1f độ/giây khi càng bắt đầu chạy' % (wl, wr)


async def t_grip_cut_by_stop(out):
    r = S.new_robot()
    await r.setup()
    task = asyncio.create_task(r.gripper('open', 5))
    await asyncio.sleep_ms(900)
    assert S.PLANT.grip_u < 0       # opening
    t0 = ms()
    await r.stop()
    await asyncio.sleep_ms(5)
    assert S.PLANT.grip_u == 0, 'gripper still on after stop()'
    assert (await task) is False and r.grip_ms < 1500, r.grip_ms
    # before setup too
    r = S.new_robot()
    task = asyncio.create_task(r.gripper('close', 5))
    await asyncio.sleep_ms(500)
    await r.stop()
    await asyncio.sleep_ms(5)
    assert S.PLANT.grip_u == 0 and (await task) is False and r.last_result == 'cut' and r.grip_ms < 600
    # app stop button
    r = S.new_robot()
    task = asyncio.create_task(r.gripper('open'))
    await asyncio.sleep_ms(500)
    vbot.robot = r
    vbot.stop_all()
    assert S.PLANT.grip_u == 0 and (await task) is False
    return 'càng tắt sau %d ms' % (ms() - t0)


async def t_grip_needs_no_imu(out):
    r = S.new_robot()
    vbot.Mpu6050 = S._raise_oserror
    try:
        with motor_runs() as runs:
            assert await r.gripper('open') and await r.gripper('close')
    finally:
        vbot.Mpu6050 = S.FakeImu
    ran(runs[0], -60, 2000)
    ran(runs[1], 60, 2000)
    assert r._imu is None and out.text() == '', out.text()


async def t_grip_bad_action(out):
    r = S.new_robot()
    try:
        await r.gripper('half')
    except ValueError:
        return ''
    raise AssertionError('no error for a wrong action')


# ---------------------------------------------------------------- gripper port (M1..M4)

PORTS = (('M1', vbot.M1), ('M2', vbot.M2), ('M3', vbot.M3), ('M4', vbot.M4))


@contextlib.contextmanager
def motor_writes():
    # every non zero duty sent to the driver, in order: [(port mask, duty)]
    seen = []
    orig = S.FakeDriver.set_motors

    def spy(self, mask, speed):
        if speed:
            seen.append((mask, speed))
        return orig(self, mask, speed)

    S.FakeDriver.set_motors = spy
    try:
        yield seen
    finally:
        S.FakeDriver.set_motors = orig


def all_off():
    return not any(S.PLANT.out.values())


async def t_grip_default_m3(out):
    r = S.new_robot()
    with motor_writes() as seen:
        assert await r.gripper('open') and opened()
        assert await r.gripper('close') and closed()
    assert r.grip_port == vbot.M3 == 4
    assert seen == [(vbot.M3, -60), (vbot.M3, 60)], seen
    assert all_off()
    return 'M3, mở duty -60, đóng +60'


async def t_grip_each_port(out):
    for name, port in PORTS:
        for arg in (port, name, name.lower()):
            r = S.new_robot()
            r.setup_gripper(arg)
            assert r.grip_port == port, (arg, r.grip_port)
        for block_first in (True, False):
            r = S.new_robot()
            S.PLANT.grip_port = port
            with motor_writes() as seen:
                if block_first:
                    r.setup_gripper(port)
                    assert r._md is None, 'setup_gripper() started the hardware'
                    await r.setup()
                else:
                    await r.setup()
                    r.setup_gripper(port)
                assert not seen, seen
                assert await r.gripper('open') and opened()
                assert await r.gripper('close') and closed()
            assert r.grip_port == port and seen == [(port, -60), (port, 60)], (name, block_first, seen)
            assert all_off()
    return 'M1..M4: chỉ cổng đã chọn chạy, khối càng trước hay sau khởi tạo robot'


async def t_grip_stop_each_port(out):
    for name, port in PORTS:
        for how in ('stop', 'stop_all', 'move'):
            for ready in (False, True):
                r = S.new_robot()
                if ready or how == 'move':
                    await r.setup()
                S.PLANT.grip_port = port
                r.setup_gripper(port)
                task = asyncio.create_task(r.gripper('open'))
                await asyncio.sleep_ms(900)
                assert S.PLANT.out[port] == -60, (name, how, S.PLANT.out)
                if how == 'stop':
                    await r.stop()
                elif how == 'move':
                    await r.move('forward', 30)
                else:
                    vbot.robot = r
                    vbot.stop_all()
                await asyncio.sleep_ms(5)
                assert all_off(), (name, how, ready, S.PLANT.out)
                assert (await task) is False
                await r.stop()
    return 'stop(), stop_all(), lệnh di chuyển mới: cổng nào cũng tắt'


async def t_grip_change_port_while_running(out):
    for ready in (False, True):
        for old, new in ((vbot.M3, vbot.M1), (vbot.M1, vbot.M2), (vbot.M2, vbot.M4), (vbot.M4, vbot.M3)):
            r = S.new_robot()
            if ready:
                await r.setup()
            r.setup_gripper(old)
            S.PLANT.grip_port = old
            task = asyncio.create_task(r.gripper('open'))
            await asyncio.sleep_ms(900)
            r.setup_gripper(old)            # the same port again changes nothing
            await asyncio.sleep_ms(50)
            assert S.PLANT.out[old] == -60 and not task.done(), S.PLANT.out
            r.setup_gripper(new)
            assert all_off() and not r._moving, S.PLANT.out
            assert (await task) is False and all_off()
            S.PLANT.grip_port = new
            assert await r.gripper('close') and closed()


async def t_grip_change_port_and_wheels(out):
    # while the gripper command still brakes the wheels: it is cut, the wheels released, no motor started
    r = S.new_robot()
    await r.setup()
    await r.move('forward', 60)
    await asyncio.sleep_ms(700)
    with motor_writes() as seen:
        task = asyncio.create_task(r.gripper('open'))
        await asyncio.sleep_ms(50)
        r.setup_gripper('M1')
        assert (await task) is False
    assert not seen and S.PLANT.brake == [False, False] and not r._moving, (seen, S.PLANT.brake)
    # a wheel command is not cut by the gripper setup
    await r.gripper('open')
    await r.move('forward', 50)
    await asyncio.sleep_ms(500)
    r.setup_gripper('M2')
    await asyncio.sleep_ms(500)
    assert r._moving and abs(S.PLANT.w[0]) > 100, S.PLANT.w
    await r.stop()


async def t_grip_bad_port(out):
    r = S.new_robot()
    for bad in ('M5', 'E1', vbot.E1, 0, 3, None):
        try:
            r.setup_gripper(bad)
        except ValueError as e:
            assert 'cổng càng phải là M1, M2, M3 hoặc M4' in str(e), e
            continue
        raise AssertionError('no error for port %r' % (bad,))
    assert r.grip_port == vbot.M3


async def t_grip_m1_m2_off_retries(out):
    # M1 and M2 only stop through the I2C register: a failed write is tried again, and reported when all fail
    for port in (vbot.M1, vbot.M2):
        r = S.new_robot()
        S.PLANT.grip_port = port
        r.setup_gripper(port)
        await r.setup()
        task = asyncio.create_task(r.gripper('open'))
        await asyncio.sleep_ms(900)
        orig = S.FakeDriver.set_motors
        fails = [2]

        def flaky(self, mask, speed):
            if mask == port and fails[0]:
                fails[0] -= 1
                raise OSError(5)
            return orig(self, mask, speed)

        S.FakeDriver.set_motors = flaky
        try:
            r.stop_now()
        finally:
            S.FakeDriver.set_motors = orig
        assert fails == [0] and all_off(), (fails, S.PLANT.out)
        assert (await task) is False
    assert 'tắt nguồn robot' not in out.text()
    S.PLANT.i2c_fail = True
    r.stop_now()
    S.PLANT.i2c_fail = False
    assert 'tắt nguồn robot' in out.text(), out.text()


def load_real_driver(level):
    # vbot_mdv2.py on fake pins: level[pin] = PWM duty (0..1023) or digital level. As on firmware 2.2, deinit()
    # leaves the pad as it was and duty() on a stopped PWM raises.
    class Pin:
        OUT = 3

        def __init__(self, n, mode=-1, value=None):
            self.n = n
            if value is not None:
                level[n] = value

        def value(self, v):
            level[self.n] = v

    class PWM:
        def __init__(self, pin, freq=0, duty=0):
            self.n = pin.n
            self.init(freq, duty)

        def init(self, freq=0, duty=0):
            self.on = True
            level[self.n] = duty

        def duty(self, d):
            if not self.on:
                raise RuntimeError('PWM inactive')
            level[self.n] = d

        def deinit(self):
            self.on = False

    class SoftI2C:
        def __init__(self, **kw):
            pass

        def writeto(self, addr, data):
            pass

        def readfrom(self, addr, n):
            return bytes([0x54])

        def writeto_mem(self, addr, reg, data):
            pass

    fakes = {'machine': types.SimpleNamespace(Pin=Pin, PWM=PWM, SoftI2C=SoftI2C),
             'setting': types.SimpleNamespace(SCL_PIN=12, SDA_PIN=11, D2_PIN=5, A3_PIN=4, A6_PIN=13, A7_PIN=14),
             'micropython': types.SimpleNamespace(const=lambda x: x)}
    old = {k: sys.modules.get(k) for k in fakes}
    sys.modules.update(fakes)
    try:
        spec = importlib.util.spec_from_file_location('vbot_mdv2_real', os.path.join(S.ROOT, 'vbot_mdv2.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        for k, v in old.items():
            if v is None:
                del sys.modules[k]
            else:
                sys.modules[k] = v
    return mod


async def t_driver_m3_m4_reverse(out):
    level = {}
    m = load_real_driver(level)
    assert (m.M1, m.M2, m.M3, m.M4) == (vbot.M1, vbot.M2, vbot.M3, vbot.M4)
    md = m.MotorDriverV2()
    on = 613   # 60% of 1023
    for port, a, b in ((m.M3, 5, 4), (m.M4, 14, 13)):
        for duty, want in ((-60, (0, on)), (60, (on, 0)), (-60, (0, on))):   # open, close, open
            md.set_motors(port, duty)
            assert (level[a], level[b]) == want, (port, duty, level[a], level[b])
            md._stop_esp(port)      # as robot._grip_off()
            md.stop(port)
            assert (level[a], level[b]) == (0, 0), (port, duty, level[a], level[b])


# ---------------------------------------------------------------- line

async def t_line_read_match(out):
    r = S.new_robot()
    assert r.line_match(0, 0, 0, 0, 0) and r.line_read(3) == 0
    F.WORLD.line_raw = [3900, 2100, 1500, 3800, 3950]
    assert r.line_read(2) == 1 and r.line_read(3) == 1 and r.line_read(1) == 0
    assert r.line_match(0, 1, 1, 0, 0)
    assert not r.line_match(0, 1, 0, 0, 0)
    assert r.line_read(0) == 0 and r.line_read(6) == 0 and r.line_read('x') == 0
    assert out.text() == '', out.text()


async def t_line_missing(out):
    r = S.new_robot()
    F.WORLD.line_present = False
    for _ in range(3):
        assert r.line_read(3) == 0 and not r.line_match(0, 0, 0, 0, 0)
    assert out.text().count('không thấy cảm biến line') == 1, out.text()
    F.WORLD.line_present = True
    F.WORLD.line_raw = [1500] * 5
    await asyncio.sleep_ms(2100)
    assert r.line_match(1, 1, 1, 1, 1), 'board plugged in later is not found'
    F.WORLD.i2c_fail = True
    assert r.line_read(1) == 0
    F.WORLD.i2c_fail = False
    await asyncio.sleep_ms(2100)
    assert r.line_read(1) == 1


# ---------------------------------------------------------------- ultrasonic

def _excluded_ok():
    bad = F.WORLD.driven & EXCLUDED
    assert not bad, 'drove excluded pins %s' % sorted(bad)


async def t_sonar_d7d8(out):
    r = S.new_robot()
    F.WORLD.sonar_cm = 30.0
    t0 = ms()
    d = r.sonar_cm()
    t = ms() - t0
    assert abs(d - 30) < 0.5 and r._sonar.pins == (10, 17), (d, r._sonar.pins)
    assert VS.load_config().get('sonar') == [10, 17]
    assert F.WORLD.driven == {10}, F.WORLD.driven
    F.WORLD.sonar_cm = 12.0
    t1 = time.ticks_us()
    assert r.sonar_cm() == d                # inside 50 ms of the last ping: last reading, no waiting
    assert time.ticks_us() - t1 < 1000
    await asyncio.sleep_ms(60)
    t1 = time.ticks_us()
    assert abs(r.sonar_cm() - 12) < 0.5
    blocked = (time.ticks_us() - t1) / 1000
    assert blocked < 5, blocked             # echo of 12 cm: about 1 ms
    _excluded_ok()
    return 'dò %d ms, đọc %.1f cm; một lần đọc sau đó chặn %.1f ms' % (t, d, blocked)


async def t_sonar_reversed_plug(out):
    r = S.new_robot()
    F.WORLD.sonar_pins = (17, 10)
    d = r.sonar_cm()
    assert abs(d - 30) < 0.5 and r._sonar.pins == (17, 10), (d, r._sonar.pins)
    assert VS.load_config().get('sonar') == [17, 10]
    _excluded_ok()
    return r._sonar.probe_log.strip()


async def t_sonar_other_pins(out):
    r = S.new_robot()
    F.WORLD.sonar_pins = (18, 21)
    t0 = ms()
    d = r.sonar_cm()
    t = ms() - t0
    assert abs(d - 30) < 0.5 and r._sonar.pins == (18, 21), (d, r._sonar.pins, r._sonar.probe_log)
    assert VS.load_config().get('sonar') == [18, 21]
    _excluded_ok()
    # next power on: the saved pair is tried first, no scan
    r2 = vbot.VisionBot()
    F.WORLD.driven = set()
    assert abs(r2.sonar_cm() - 30) < 0.5 and r2._sonar.probe_log.strip() == '18/21', r2._sonar.probe_log
    assert F.WORLD.driven == {18}
    return 'quét %d ms (%s)' % (t, r._sonar.probe_log.strip())


async def t_sonar_missing(out):
    r = S.new_robot()
    F.WORLD.sonar_pins = None
    t0 = ms()
    vals = [r.sonar_cm() for _ in range(3)]
    t = ms() - t0
    assert vals == [999, 999, 999], vals
    assert out.text().count('không thấy cảm biến khoảng cách') == 1, out.text()
    assert t < 1500, t
    assert VS.load_config().get('sonar') == [], VS.load_config()
    _excluded_ok()
    # next power on: "not found" is saved, so only D7/D8 and D8/D7 are tried (no scan of the other pins)
    r2 = vbot.VisionBot()
    F.WORLD.driven = set()
    t0 = ms()
    assert r2.sonar_cm() == 999
    t2 = ms() - t0
    assert F.WORLD.driven <= {10, 17}, F.WORLD.driven
    return 'lần đầu dò hết %d ms; lần khởi động sau %d ms, chỉ thử D7/D8; trả 999' % (t, t2)


async def t_sonar_range(out):
    r = S.new_robot()
    for cm, want in ((10, 10), (50, 50), (300, 300), (None, 999), (1.0, 999)):
        F.WORLD.sonar_cm = cm
        await asyncio.sleep_ms(60)
        d = r.sonar_cm()
        assert abs(d - want) < 0.5, (cm, d)
    F.WORLD.sonar_cm = 20.0
    await asyncio.sleep_ms(60)
    assert r.sonar_cm() < 30
    await asyncio.sleep_ms(60)
    assert not (r.sonar_cm() > 30)


# ---------------------------------------------------------------- colour

def _surface(name, total=15000):
    for n, cr, cg, cb in VS.BUILTIN:
        if n == name:
            return (int(cr * total), int(cg * total), int(cb * total))
    raise KeyError(name)


async def t_color_led_and_read(out):
    r = S.new_robot()
    assert not F.WORLD.led
    c = r.color()
    assert F.WORLD.led, 'white LED not turned on'
    for a, b in zip(c, F.WORLD.surface):
        assert abs(a - b) < 0.03 * b, (c, F.WORLD.surface)
    F.WORLD.surface = _surface('red')
    await asyncio.sleep_ms(250)          # background task picks the new surface up
    c2 = r.color()
    assert abs(c2[0] - F.WORLD.surface[0]) < 0.03 * F.WORLD.surface[0], c2
    return 'nền %s, đỏ %s' % (c, c2)


async def t_color_learn_and_match(out):
    r = S.new_robot()
    learned = {}
    surfaces = {'red': _surface('red'), 'green': _surface('green'), 'blue': _surface('blue'),
                'floor': _surface('white'), 'line': (900, 1000, 800)}
    for name, srf in surfaces.items():
        F.WORLD.surface = srf
        await asyncio.sleep_ms(250)
        learned[name] = r.color()
    for name, srf in surfaces.items():
        F.WORLD.surface = srf
        await asyncio.sleep_ms(250)
        hits = sorted(k for k, v in learned.items() if r.is_color(v))
        assert hits == [name], (name, hits)
    # the same colour a bit darker (sensor a little higher) still matches; much darker does not
    F.WORLD.surface = tuple(int(x * 0.8) for x in surfaces['red'])
    await asyncio.sleep_ms(250)
    assert r.is_color(learned['red'])
    F.WORLD.surface = tuple(int(x * 0.4) for x in surfaces['red'])
    await asyncio.sleep_ms(250)
    assert not r.is_color(learned['red'])
    return 'học 5 màu, mỗi màu chỉ khớp chính nó'


async def t_color_builtin(out):
    r = S.new_robot()
    cases = (('red', 'red'), ('green', 'green'), ('blue', 'blue'), ('white', None), ('yellow', None),
             ('magenta', None))
    for surf, want in cases:
        F.WORLD.surface = _surface(surf)
        await asyncio.sleep_ms(250)
        got = [n for n in ('red', 'green', 'blue') if r.is_color(n)]
        assert got == ([want] if want else []), (surf, got)
    F.WORLD.surface = (400, 450, 350)    # black line: too dark
    await asyncio.sleep_ms(250)
    assert not any(r.is_color(n) for n in ('red', 'green', 'blue'))
    assert not r.is_color('purple') and 'màu có sẵn chỉ có' in out.text()
    assert not r.is_color(5) and 'ô màu cần gắn' in out.text()


async def t_color_missing(out):
    r = S.new_robot()
    F.WORLD.color_present = False
    for _ in range(3):
        assert r.color() == (0, 0, 0) and not r.is_color('red') and not r.is_color((1, 2, 3))
    assert out.text().count('không thấy cảm biến màu') == 1, out.text()


async def t_sensors_while_driving(out):
    # reading sensors in the student's loop must not break a precise move
    r = S.new_robot()
    await r.setup()
    F.WORLD.sonar_cm = 60.0

    async def reader():
        while True:
            r.sonar_cm()
            r.line_match(0, 0, 0, 0, 0)
            r.is_color('red')
            await asyncio.sleep_ms(20)

    task = asyncio.create_task(reader())
    ok = await r.move_distance('forward', 30, 50)
    task.cancel()
    assert ok and abs(S.PLANT.distance() - 30) < 1.0, S.PLANT.distance()
    return 'đi %.2f cm khi vòng đọc cảm biến chạy' % S.PLANT.distance()


async def t_grip_overlap(out):
    # a second gripper command while the first runs: the second one owns the motor for its whole time
    res = []
    for ready in (False, True):
        r = S.new_robot()
        if ready:
            await r.setup()
        a = asyncio.ensure_future(r.gripper('open'))
        await asyncio.sleep_ms(1000)
        ok_b = await r.gripper('close')
        ok_a = await a
        assert ok_a is False and ok_b and r.last_result == 'done', (ready, ok_a, ok_b, r.last_result)
        assert closed() and S.PLANT.grip_u == 0 and 2000 <= r.grip_ms <= 2030, (ready, S.PLANT.grip_pos, r.grip_ms)
        res.append('%s: lệnh sau chạy %d ms' % ('đã khởi tạo' if ready else 'chưa khởi tạo', r.grip_ms))
    return '; '.join(res)


async def t_grip_off_without_i2c(out):
    # the driver bus fails while the gripper runs: M3 (ESP32 pins) must still go off
    r = S.new_robot()
    await r.setup()
    task = asyncio.ensure_future(r.gripper('open'))
    await asyncio.sleep_ms(900)
    S.PLANT.i2c_fail = True
    r.stop_now()
    await asyncio.sleep_ms(20)
    assert S.PLANT.grip_u == 0, 'gripper still on'
    assert (await task) is False
    S.PLANT.i2c_fail = False


TESTS = [t_grip_runs_for_seconds, t_grip_default_2_seconds, t_grip_five_seconds_most, t_grip_zero_negative_not_a_number,
         t_grip_same_command_runs_full, t_grip_holds_object, t_grip_stops_wheels_first, t_grip_cut_by_stop,
         t_grip_needs_no_imu, t_grip_bad_action, t_grip_overlap, t_grip_off_without_i2c,
         t_grip_default_m3, t_grip_each_port, t_grip_stop_each_port, t_grip_change_port_while_running,
         t_grip_change_port_and_wheels, t_grip_bad_port, t_grip_m1_m2_off_retries, t_driver_m3_m4_reverse,
         t_line_read_match, t_line_missing, t_sonar_d7d8,
         t_sonar_reversed_plug, t_sonar_other_pins, t_sonar_missing, t_sonar_range, t_color_led_and_read,
         t_color_learn_and_match, t_color_builtin, t_color_missing, t_sensors_while_driving]


async def run_all(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        out = S.Out()
        t0 = time.monotonic()
        try:
            with contextlib.redirect_stdout(out):
                note = await asyncio.wait_for(t(out), 120)
            print('PASS %-28s %5.1f s  %s' % (t.__name__, time.monotonic() - t0, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-28s %r' % (t.__name__, e))
            print('     log:', out.text().strip().replace('\n', ' | ')[:600])
        for task in asyncio.all_tasks():
            if task is not asyncio.current_task():
                task.cancel()
        await asyncio.sleep(0.01)
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    sys.exit(1 if loop.run_until_complete(run_all(sys.argv[1:])) else 0)

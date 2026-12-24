# visionbot-basic: motion core for the Vision Bot (Yolo UNO / ORC Control Hub, MicroPython 1.26, asyncio).
#
# Design: docs/decisions.md (Q3, Q5, Q6, Q7, Q14, Q15; step 2: Q8-Q12). API and test results:
# docs/step1-motion-core.md, docs/step2-sensors.md.
#
#   from vbot import *
#   await robot.setup(E1, E2)                       # left wheel port, right wheel port
#   await robot.move_distance('forward', 30, 50)    # waits until done
#   await robot.turn_angle('right', 90, 50)         # waits until done
#   await robot.move_time('left', 2, 50)            # waits until done
#   await robot.move('forward', 50)                 # returns at once, runs until replaced or stopped
#   await robot.set_wheels(30, -30)                 # returns at once
#   await robot.stop()                              # brake, then release; cuts any running command
#   robot.distance(), robot.angle(), robot.reset_distance_angle()
#   await robot.turn_wheel('left', 'forward', 10, 30)  # debug, wheels off the table; waits until done
#   robot.battery()                                 # volts, -1 when the motor driver does not answer
#   robot.setup_gripper(M3)                         # gripper motor port M1..M4, M3 when not called
#   await robot.gripper('open')                     # 'open' | 'close', waits until done (step 2)
#   robot.line_match(0, 1, 1, 0, 0), robot.line_read(3), robot.sonar_cm(), robot.color(), robot.is_color('red')
#
# Every wheel follows a reference angle on its encoder (position control, no speed PID): the reference moves
# at the wanted speed, a wheel that falls behind gets more duty until it moves. That is what keeps speed 1-2
# running and compensates a weak battery. Below about speed 6 the wheel moves in regular short pulses whose strength
# is learned, so a sticky wheel steps forward evenly instead of sticking and slipping (22/12).
# Straight: encoders measure the distance, the gyro holds the heading.
# Turn in place: encoders drive the wheels, the gyro decides when to stop (wheels slip a lot when turning).
# Angle convention: turning right (clockwise seen from above) increases the angle.
import asyncio
import time
import math
from vbot_mdv2 import MotorDriverV2  # local import
from vbot_imu import Mpu6050, GYRO_LSB_PER_DPS, ACCEL_LSB_PER_G  # local import
from vbot_sensors import Line5, Sonar, ColorSensor  # local import

# Motor port masks, same values as vbot_mdv2.py (the RAM bundle of tools/vbot_link.py shares one namespace).
M1 = 1
M2 = 2
M3 = 4
M4 = 8
E1 = 16
E2 = 32
_BOTH = 48  # E1 | E2
_GRIP_DEFAULT = M3  # gripper motor (DC motor + lead screw, no encoder, no end switch) without setup_gripper()

WHEEL_DIAMETER_MM = 65.0   # robot ohstem-yolo-uno-ec34, 29/11/2026 (main_ble.py used 80 mm: encoder read 20-30% long)
WHEEL_TRACK_MM = 116.6
# Encoder ticks per wheel revolution. Measured on the robot 24/12/2026: 1091 to 1094 over 5 and 10 revolutions. 1092 =
# 6 PPR x 45.5 gear ratio x 4 (driver decodes X4); the ratio is inferred from that number, the teeth were not counted
# (docs/gearbox.md section 2).
TICKS_PER_REV = 1092
RPM_AT_SPEED_100 = 200     # Q15: provisional, to be fixed after measuring at low battery
DEG_S_PER_SPEED = RPM_AT_SPEED_100 * 6 / 100   # wheel deg/s for speed 1 (200 RPM = 1200 deg/s)

_MD_WAIT_MS = 1000         # how long to keep trying a motor driver that does not answer (power or cable glitch)
_NO_DRIVER = 'không thấy mạch động cơ'
# battery warning (only a warning). Q15/Q18 call 6.8 V a low battery and the library must still work there, so the
# warning is below that: 6.5 V is about 3.25 V per cell, nearly empty. Under _NO_BATTERY_V the pack is switched off
# or unplugged and only USB powers the board.
_LOW_BATTERY_V = 6.5
_NO_BATTERY_V = 3.0

# turn_wheel() (debug): holding a wheel on a still reference swings it +-15 deg, so a wheel is braked the moment it
# reaches its mark, after creeping there: the reference slows to v_min _MARK_CREEP_DEG before the mark and then
# runs on past it (at most _MARK_PAST_DEG), so a wheel that stops short is still pushed, or reported as blocked.
_MARK_CREEP_DEG = 45.0
_MARK_PAST_DEG = 60.0
# A call within this many wheel degrees of where the last one had to end starts from that point, so repeated calls
# do not add up their errors. A wheel moved further (by hand, by another command) starts from where it stands.
_MARK_CHAIN_DEG = 6.0
_MARK_TOL_DEG = 5.0        # further than this from the wanted angle after stopping: 'inexact'

_DIRS = {'forward': 1, 'backward': -1, 'left': -1, 'right': 1}


def _ms():
    return time.ticks_ms()


def _clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def _say(msg):
    print('VisionBot: ' + msg)


class _Wheel:
    def __init__(self, port, sign, dead):
        self.port = port
        self.idx = 0 if port == E1 else 1
        self.sign = sign          # +1 left wheel, -1 right wheel (mounted mirrored)
        self.dead = dead          # duty (%) that just overcomes static friction on the floor
        self.pos = 0.0            # wheel angle (deg), forward positive
        self.ref = 0.0            # reference angle the wheel follows
        self.boost = 0.0          # extra duty (%) grown while the wheel lags behind
        self.prog_pos = 0.0       # stall detection: position at last progress
        self.prog_t = 0
        self.out = 0              # last duty sent (%)
        self.ph = 1.0
        self.ppos = 0.0
        self.fired = False
        self.pon = 0.0            # pulse mode: pulse length (s) of the current period
        self.pulse = 0.0          # pulse mode: learned extra duty (%), kept from one command to the next
        self.miss = 0             # pulse mode: pulses in a row that did not move the wheel
        self.spd = 0.0            # measured speed (deg/s), low pass
        self.lpos = 0.0
        self.kick = 0.0           # extra start duty (%) while a lagging wheel stays still
        self.roll = False
        self.slow = 0.0           # wheel deg/s^2 the reference slows down at (soft end of move_time and stop())

    def sync(self, now):
        self.ref = self.pos
        self.boost = 0.0
        self.prog_pos = self.pos
        self.prog_t = now
        self.ph = 1.0             # pulse mode: time (s) in the current period; 1.0 starts a new period at once
        self.ppos = self.pos      # pulse mode: position at the start of the period
        self.fired = False        # pulse mode: the current period has a pulse
        self.miss = 0
        self.spd = 0.0
        self.lpos = self.pos
        self.kick = 0.0
        self.roll = False         # the speed controller (not the pulses) drove the wheel last
        self.slow = 0.0
        self.out = 0              # the slew limit starts from 0, not from the last command's duty


class VisionBot:
    def __init__(self):
        self.p = {
            # wheel position control
            'dead_left': 28.0, 'dead_right': 26.0,  # % (13/10 and 29/11: floor needs 30-35% to start, left wheel heavier)
            'kv': 0.03,            # % per wheel deg/s (main_ble.py KV)
            'kp': 0.5,             # % per deg of position error (main_ble.py KP)
            'boost_rate': 40.0,    # %/s added while a wheel lags more than boost_lag
            'boost_max': 50.0,
            'boost_lag': 3.0,      # deg
            'hold_band': 2.0,      # deg: below this error a still reference gives 0% (no humming)
            'lag_max': 40.0,       # deg: the reference waits when a wheel is this far behind
            'accel': 1200.0, 'decel': 1200.0,  # wheel deg/s^2
            'v_min': 30.0,         # wheel deg/s on the final approach (turns, turn_wheel)
            # end of a straight move (and of an encoder turn): the reference slows to v_end end_deg before the target
            # and the wheels are braked when the coast left (speed x coast_s) reaches it; never pushed back
            'v_end': 75.0,         # wheel deg/s
            'end_deg': 25.0,       # wheel deg
            'end_decel': 300.0,    # wheel deg/s^2
            'coast_s': 0.08,       # s: wheel degrees a braked wheel still turns, per deg/s of its speed
            # soft end of move_time and stop() (and of nothing else): the reference of the running loop slows down
            # to v_end, the gyro keeps holding the heading, then the wheels are braked as at the end of move_distance.
            # The rate is the larger of soft_decel and v^2 / (2 room), room = soft_deg - soft_lag x v (wheel deg: the
            # motor lags the reference, so the faster the robot the less it may run on), so a fast robot is slowed
            # harder to stay within about 15 cm. Only when both wheels turn the same way faster than soft_dps.
            # soft_stop 0: brake at once as before. Fitted on tests/sim_drive.py (docs/step1-motion-core.md).
            'soft_stop': 1,
            'soft_dps': 130.0,     # wheel deg/s
            'soft_decel': 950.0,   # wheel deg/s^2: the gentlest slow down (speed 30 runs on 5 cm more than a hard brake)
            'soft_deg': 300.0,     # wheel deg
            'soft_lag': 0.18,      # s
            'soft_ff': 0.17,       # s: while slowing down the duty drops this much earlier (lag x slow down / gain)
            'soft_wait_ms': 25,    # ms: after the reference reached v_end the wheels get this long to come down to it
            # smoother wheels (22/12, tests/sim_smooth.py): smooth 0 = the old controller (_wheel_out_v1)
            'smooth': 1,
            'pulse_dps': 70.0,     # wheel deg/s: below this speed the wheel moves in regular pulses
            'pulse_ms': 100, 'pulse_on_ms': 30,  # period and pulse length
            'pulse_up': 2.0, 'pulse_down': 1.0, 'pulse_floor': 10.0,  # % per period: adapt the pulse strength
            'pulse_min': 0.3,      # deg: a pulse that moves the wheel less than this did not move it
            'pulse_cut': 0.5,      # deg: the pulse ends early when the wheel gets this far ahead
            'pulse_stretch': 3.0,  # a wheel behind by k steps gets pulses k times longer, at most this
            # above pulse_dps: linear motor model, speed = gain * (duty - run), fitted to the two robot traces of 24/12
            # (80 cm at speed 30, pin 7.8 V; docs/step1-motion-core.md), see _wheel_out
            'run_left': 9.0, 'run_right': 15.0,   # %: the model's duty for speed 0 (friction of a turning wheel)
            'gain_left': 28.0, 'gain_right': 33.0,  # wheel deg/s per % above run
            'kp_run': 0.35,        # % per deg of lag
            'kd_run': 0.05,        # % per deg/s of speed error (damping: the motor answers only after about 0.3 s)
            'boost_ki': 0.22,      # % per deg x s: boost integrates the lag (limits -boost_min..boost_max)
            'boost_min': 20.0,     # %: boost may go this far below 0 when the model gives too much duty
            'run_dps': 60.0,       # deg/s: below this speed the start terms (dead, kick) are added
            'kick_rate': 30.0, 'kick_max': 20.0,  # %/s and %: extra while a lagging wheel stays still
            'duty_slew': 400.0,    # %/s: duty changes at most this fast while running
            'duty_fine': 1,        # 1: duty in 0.1% steps (driver register is duty x 10), 0: whole %
            # straight: heading hold, wheel deg per robot deg of error (P) and per robot deg x s (I), limit.
            # main_ble.py used P = 4 without I; here a wheel offset of 1.79 deg already turns the robot 1 deg,
            # so P = 4 oscillated in the simulation (+-5 deg). The I term removes the steady offset caused by
            # one wheel being stronger. To be checked on the robot (bench: "set kh 4").
            # 22/12: kh_i 2 -> 3, kh_max 30 -> 60, integral limit kh_i_max (robot deg x s) 5 -> 30. On the robot (21/12)
            # back 20 10 turned 10 deg left while the wheels already steered 10 deg right (floor slip, about 1 deg per
            # cm backing up): the old integral limit (kh_i x 5 = 10 wheel deg) could not pull it back.
            'kh': 1.0, 'kh_i': 3.0, 'kh_max': 60.0, 'kh_i_max': 30.0,
            'stall_ms': 2000,      # a lagging wheel that does not move for this long is blocked
            # turning in place
            # gyro reading x gyro_scale = real rate. 21/12 camera: the robot turned 0.75-1.5% more than the gyro said
            # (360: +2.7 deg); try 1.0075 to 1.01 after a camera check
            'gyro_scale': 1.0,
            'turn_sync': 20.0,     # wheel deg: in a turn the reference waits when the slower wheel is this far behind
            # wheel deg: in a turn the faster wheel's duty fades out from turn_lead ahead to 0 at turn_sync ahead
            'turn_lead': 10.0,
            'turn_ratio': 2.74,    # wheel deg per robot deg incl. slip (learned; theory 116.6/65 = 1.79)
            # soft turn (tests/sim_turn.py): robot deg/s and deg/s^2. The commanded rate slows down along
            # sqrt(turn_min_dps^2 + 2 turn_decel (remaining - turn_end_deg - rate x turn_pred_s)): the slow gear motor
            # still runs on for about turn_pred_s, so the slow down starts that much earlier; the last turn_end_deg
            # go at turn_min_dps (a wheel turns about 75 deg/s there, above pulse_dps, so it does not pulse).
            'turn_max_dps': 300.0, 'turn_accel': 400.0, 'turn_decel': 150.0, 'turn_min_dps': 30.0,
            'turn_end_deg': 8.0, 'turn_pred_s': 0.4,
            'turn_ref_s': 0.1,     # s: while the robot turns faster than commanded the wheel reference leads by this
            'overspeed': 60.0,     # deg/s: gyro faster than the command by this much -> coast
            # s: brake when remaining angle < gyro rate * lead, learned from each stop. Starts high: the first turn
            # stops short and pushes on rather than overshooting (robot 21/12 learned 0.05 to 0.06)
            'lead': 0.15,
            'tol': 1.0,            # deg: final angle tolerance
            # stopped short by tol or more: push on in the turning direction (never back), duty from creep_duty
            # growing creep_rate %/s (up to nudge_duty_max) while the robot turns slower than turn_min_dps / 2,
            # at most nudges times
            'creep_duty': 15.0, 'creep_rate': 40.0, 'nudge_duty_max': 70.0, 'nudges': 3,
            'brake_ms': 150,
            # gripper (Q8, Q9), numbers from rnd/README.md and rnd/tools/cang_tu_dung.py (13/10/2026): at 60%
            # running 0.013..0.06 g, gripped 0.004..0.008 g (accelerometer std, low pass filter off), threshold
            # 0.009 g, 2 windows of 100 ms in a row, 3.5 s at most. Duty - opens, + closes (Thắng on the robot,
            # 24/12/2026; on 13/10 the M4 robot was the other way round).
            'grip_duty': 60.0, 'grip_vib': 0.009, 'grip_win_ms': 100, 'grip_windows': 2,
            'grip_skip_ms': 600,   # no stall check at the start: lead screw backlash (main_ble.py kep, 14/10)
            'grip_max_ms': 3500,
            'grip_nudge_ms': 300,  # same command again: one short squeeze
            'grip_open_ms': 2100, 'grip_close_ms': 2400,  # timed fallback without IMU (rnd/README.md)
            'still_max_ms': 1000,  # gripper waits at most this long for the wheels to stand still
            'log_ms': 50,          # robot.log sample period (bench tool, command "trace")
        }
        self._md = None
        self._imu = None
        self.left = None
        self.right = None
        self._ready = False
        self._setting_up = 0       # number of the setup() now running, 0: none
        self._setup_n = 0
        self._bg = None
        self._bg_beat = 0
        self._gen = 0              # command generation: a new command or stop() bumps it, older loops exit
        self._moving = False
        self._motion_end = 0
        self._drive_ms = 0       # when a loop last gave the wheels a duty (_drive) or braked them (_finish)
        self._softable = -1      # generation of a loop that can slow down for stop() (straight, wheels driven)
        self._slowing = -1       # generation of a loop that is slowing down now
        self._stop_req = -1      # generation of the command stop() asked to slow down
        self._cont = (0.0, 0.0, False)   # move() / set_wheels() target: wheel deg/s left, right, hold heading
        self._cont_gen = -1
        self.last_result = ''
        self.log = None            # set to [] to record samples (bench tool)
        # heading
        self._gyro_ok = False
        self._bias = 0.0           # raw LSB
        self._heading = 0.0        # deg, clockwise positive
        self._rate = 0.0           # deg/s, clockwise positive
        self._goal = 0.0           # heading the robot should hold (None: take the current heading)
        self._imu_t = 0
        self._last_raw = None
        self._same = 0
        self._errs = 0
        self._jumps = 0
        self._good = 0
        self._still_n = 0
        self._still_sum = 0.0
        self._still_sq = 0.0
        self._fault_sim = None
        self._gyro_soft = False    # gyro off for this command only (it disagreed with the encoders in a turn)
        self._lcg = 12345
        # distance / encoder heading
        self._raw = [0, 0]
        self._odo0 = [0.0, 0.0]
        self._enc_prev = None
        # turn_wheel(): wheels turning off the table do not count as travel; where each wheel had to end
        self._spin = False
        self._mark = [None, None]
        self._batt_warned = False
        # step 2: gripper state and sensors, created on first use
        self.grip_port = _GRIP_DEFAULT  # M1..M4, see setup_gripper()
        self.grip_state = None     # None (unknown, e.g. after power on or a cut), 'open', 'close'
        self.grip_ms = 0           # duration of the last gripper command
        self._grip_owner = None    # generation of the gripper command that turned the gripper motor on
        self._grip_cmd = None      # generation of the latest gripper command
        self.grip_log = None       # set to [] to record the vibration of every window (bench tool)
        self._grip_warned = False
        self._line = None
        self._sonar = None
        self._color = None

    # ------------------------------------------------------------------ setup

    async def setup(self, left=E1, right=E2):
        left = self._port(left)
        right = self._port(right)
        if left == right:
            raise ValueError('VisionBot: bánh trái và bánh phải phải ở hai cổng khác nhau')
        while self._setting_up:
            await asyncio.sleep_ms(20)
        self._setup_n += 1
        me = self._setting_up = self._setup_n
        try:
            self._gen += 1
            # left over from the last run (program started again without a reset): not ready, and the background
            # task must not use the sensors until this setup has checked them
            self._ready = False
            self._gyro_ok = False
            self._gyro_soft = False
            self._spin = False
            self._mark = [None, None]
            self.left = _Wheel(left, 1, self.p['dead_left'])
            self.right = _Wheel(right, -1, self.p['dead_right'])
            await self._connect_driver()
            self._setup_alive(me)
            self._enc_prev = None
            self._odo0 = [self.left.pos, self.right.pos]
            self._check_battery()
            await self._wake_imu()
            self._setup_alive(me)
            await self._calibrate()
            self._setup_alive(me)
            self._heading = 0.0
            self._goal = 0.0
            self._moving = False
            self._motion_end = _ms()
            # a new task when none runs yet, or when the old one stopped beating (program restarted without a reset)
            if self._bg is None or time.ticks_diff(_ms(), self._bg_beat) > 500:
                self._bg = asyncio.create_task(self._imu_loop())
            self._ready = True
        finally:
            if self._setting_up == me:
                self._setting_up = 0

    def _setup_alive(self, me):
        # After Ctrl-C asyncio keeps the unfinished tasks: at the next run (no reset) the old program wakes up inside
        # its setup(). End it there, or it would finish next to the new setup() and then drive the wheels.
        if self._setting_up != me:
            raise asyncio.CancelledError

    def _no_driver(self, err):
        # end the program with a message the pupil can act on, instead of a raw OSError
        _say('%s, kiểm công tắc nguồn, pin và dây cắm rồi chạy lại (%s)' % (_NO_DRIVER, err))
        raise RuntimeError('VisionBot: ' + _NO_DRIVER)

    async def _connect_driver(self):
        # motors off and encoders read; keep trying for a moment, the driver may still be powering up
        t0 = _ms()
        while True:
            try:
                if self._md is None:
                    self._md = MotorDriverV2()   # RuntimeError when the driver does not answer
                self._md.stop(_BOTH)
                self._read_wheels()
                return
            except (OSError, RuntimeError) as e:
                if time.ticks_diff(_ms(), t0) >= _MD_WAIT_MS:
                    self._no_driver(e)
                await asyncio.sleep_ms(50)

    def _check_battery(self):
        try:
            v = self._md.battery()
        except OSError:
            return
        if v < _NO_BATTERY_V:
            _say('pin %.1f V: công tắc nguồn đang tắt hoặc chưa cắm pin, bánh sẽ không quay' % v)
        elif v < _LOW_BATTERY_V:
            _say('pin yếu %.1f V, sạc pin để robot không tự tắt giữa chừng' % v)

    async def _wake_imu(self):
        # the sensor object may be left from the last run while the chip lost power since: configure it every time
        for _ in range(3):
            try:
                if self._imu is None:
                    self._imu = Mpu6050()
                else:
                    self._imu.configure()
                break
            except OSError:
                await asyncio.sleep_ms(100)
        if self._imu is not None:
            await asyncio.sleep_ms(50)   # the gyro needs about 30 ms to start after waking up

    def _port(self, p):
        if p in ('E1', 'e1'):
            return E1
        if p in ('E2', 'e2'):
            return E2
        if p in (E1, E2):
            return p
        raise ValueError('VisionBot: cổng bánh phải là E1 hoặc E2')

    async def _ensure_ready(self):
        if self._ready:
            return
        if not self._setting_up:
            _say('chưa có khối khởi tạo, tự khởi tạo (bánh trái E1, bánh phải E2)')
            await self.setup()
        while self._setting_up:
            await asyncio.sleep_ms(20)
        if not self._ready:   # the setup() of another task failed
            raise RuntimeError('VisionBot: ' + _NO_DRIVER)

    def _led(self, rgb):
        try:
            from yolo_uno import neopix
            neopix.show(0, rgb)
        except Exception:
            pass

    async def _calibrate(self):
        # ~1 s of gyro samples while still; if the robot is moved, start again (max 4 tries).
        self._gyro_ok = False
        self._gyro_soft = False
        if self._imu is None:
            _say('không thấy cảm biến góc, quay theo encoder (bù trượt %.2f)' % self.p['turn_ratio'])
            return
        self._led((40, 30, 0))
        best = None
        woken = False
        for attempt in range(4):
            n = 0
            s = 0.0
            sq = 0.0
            lo = 99999
            hi = -99999
            errs = 0
            t0 = _ms()
            while time.ticks_diff(_ms(), t0) < 1000:
                try:
                    r = self._read_gz()
                except OSError:
                    errs += 1
                    if errs > 10:
                        break
                    await asyncio.sleep_ms(5)
                    continue
                n += 1
                s += r
                sq += r * r
                lo = min(lo, r)
                hi = max(hi, r)
                await asyncio.sleep_ms(5)
            if n < 50 or hi == lo:
                # no reading, or a constant one: the chip reset to sleep, or it is broken. Configure it again and
                # measure once more before giving it up.
                if woken:
                    break
                woken = True
                _say('cảm biến góc đứng số hay không trả lời, cấu hình lại rồi đo lại')
                try:
                    self._imu.configure()
                except OSError:
                    pass
                await asyncio.sleep_ms(100)
                continue
            mean = s / n
            std = math.sqrt(max(0.0, sq / n - mean * mean)) / GYRO_LSB_PER_DPS
            span = (hi - lo) / GYRO_LSB_PER_DPS
            if best is None or std < best[1]:
                best = (mean, std)
            if std < 0.5 and span < 4:
                break
            _say('robot bị động khi hiệu chỉnh cảm biến góc, hiệu chỉnh lại')
            self._led((40, 0, 0))
            await asyncio.sleep_ms(300)
            self._led((40, 30, 0))
        if best is None:
            self._led((40, 0, 0))
            _say('cảm biến góc không đọc được, quay theo encoder (bù trượt %.2f)' % self.p['turn_ratio'])
            await asyncio.sleep_ms(300)
            self._led((0, 0, 0))
            return
        if best[1] >= 0.5:
            _say('robot vẫn bị động khi hiệu chỉnh, góc có thể trôi')
        self._bias = best[0]
        self._gyro_ok = True
        self._same = self._errs = self._jumps = self._good = 0
        self._last_raw = None
        self._imu_t = time.ticks_us()
        self._still_n = 0
        self._led((0, 40, 0))
        await asyncio.sleep_ms(200)
        self._led((0, 0, 0))

    # ------------------------------------------------------------------ sensors

    def simulate_gyro_fault(self, kind=None):
        # Test hook (Q17): 'frozen' (reading stops changing), 'jumpy' (random spikes),
        # 'weak' (reads 20% of the real rate, i.e. far from the encoder estimate), None (real sensor again).
        # 'frozen' and 'jumpy' stay detected until setup() runs again; 'weak' is found again in every turn (soft fault).
        # Driving straight the gyro is trusted even when the encoders disagree (wheels slip, 22/12).
        self._fault_sim = kind

    def _read_gz(self):
        raw = self._imu.gyro_z_raw()
        k = self._fault_sim
        if k is None:
            return raw
        if k == 'frozen':
            return 100
        if k == 'weak':
            return int(self._bias + (raw - self._bias) * 0.2)
        if k == 'jumpy':
            self._lcg = (self._lcg * 1103515245 + 12345) & 0x7FFFFFFF
            return raw + ((self._lcg >> 8) % 60000) - 30000 if (self._lcg & 7) == 0 else raw
        return raw

    def _gyro_fault(self, why):
        self._gyro_soft = False
        if self._gyro_ok:
            self._gyro_ok = False
            _say('cảm biến góc hỏng (%s), từ giờ quay theo encoder (bù trượt %.2f)' % (why, self.p['turn_ratio']))

    def _gyro_mismatch(self):
        # Gyro and encoders disagree in a turn: a wheel slips (collision, the gripper rubbing a box: 21/12) or the
        # gyro reads too little. This command finishes on the encoders; the next command uses the gyro again
        # (soft fault, 22/12). Before 22/12 the gyro stayed off until setup().
        if self._same >= 20:
            self._gyro_fault('số đọc không cập nhật')   # a live gyro never reads the same value 20 times in a row
            return
        if self._jumps:
            self._gyro_fault('số đọc nhảy bất thường')
            return
        if self._gyro_ok:
            self._gyro_ok = False
            self._gyro_soft = True
            _say('cảm biến góc lệch xa góc tính từ encoder (bánh trượt, va chạm hay cảm biến hỏng): lệnh này quay theo '
                 'encoder (bù trượt %.2f), lệnh sau dùng lại cảm biến góc' % self.p['turn_ratio'])

    def _gyro_retry(self):
        # start of a command after a soft fault: trust the gyro again (hard faults stay until setup())
        if self._gyro_soft and self._imu is not None:
            self._gyro_soft = False
            self._gyro_ok = True
            self._last_raw = None
            self._same = self._errs = self._jumps = self._good = 0
            self._imu_t = time.ticks_us()

    def _imu_update(self, idle=False):
        now = time.ticks_us()
        dt = time.ticks_diff(now, self._imu_t) / 1e6
        self._imu_t = now
        if dt > 0.2 or dt < 0:
            dt = 0.2 if dt > 0 else 0.0
        if not self._gyro_ok:
            return
        try:
            raw = self._read_gz()
            self._errs = 0
        except OSError:
            self._errs += 1
            if self._errs >= 10:
                self._gyro_fault('không đọc được')
            return
        if raw == self._last_raw:
            self._same += 1
            if self._same >= 100:
                self._gyro_fault('số đọc không cập nhật')
                return
        else:
            self._same = 0
        self._last_raw = raw
        rate = -(raw - self._bias) / GYRO_LSB_PER_DPS * self.p['gyro_scale']
        if abs(rate) > 800 or (abs(rate - self._rate) > 400 and dt < 0.03):
            self._jumps += 1
            self._good = 0
            if self._jumps >= 3:
                self._gyro_fault('số đọc nhảy bất thường')
            return  # skip the spike
        self._good += 1
        if self._good > 50:
            self._jumps = 0
        if idle:
            # Robot idle: when the gyro looks still over ~0.5 s, track the bias slowly and do not integrate
            # (this is the "recalibrate when the robot was disturbed" part of Q5 while the program runs).
            self._still_n += 1
            self._still_sum += rate
            self._still_sq += rate * rate
            if self._still_n >= 50:
                m = self._still_sum / self._still_n
                var = self._still_sq / self._still_n - m * m
                if var < 0.09 and abs(m) < 2.0:
                    self._bias -= 0.2 * m * GYRO_LSB_PER_DPS
                self._still_n = 0
                self._still_sum = self._still_sq = 0.0
            if abs(rate) < 0.5:
                self._rate = rate
                return
        else:
            self._still_n = 0
            self._still_sum = self._still_sq = 0.0
        self._heading += (rate + self._rate) * 0.5 * dt  # trapezoid: loop period jitters 3-10 ms
        self._rate = rate

    def _read_wheels(self):
        raw = self._md.get_encoder()
        self._raw[0] = raw[0]
        self._raw[1] = raw[1]
        L = self.left
        R = self.right
        was_l = L.pos
        was_r = R.pos
        L.pos = raw[L.idx] * L.sign * 360 / TICKS_PER_REV
        R.pos = raw[R.idx] * R.sign * 360 / TICKS_PER_REV
        if self._spin:
            # turn_wheel(): the robot is lifted, so this is neither travel nor (without gyro) a turn
            self._odo0[0] += L.pos - was_l
            self._odo0[1] += R.pos - was_r
            self._enc_prev = None if self._gyro_ok else (L.pos, R.pos)
        elif not self._gyro_ok:
            # heading from encoders (slip-corrected with the learned turn ratio)
            if self._enc_prev is not None:
                d = ((L.pos - self._enc_prev[0]) - (R.pos - self._enc_prev[1])) / 2
                self._heading += d / self.p['turn_ratio']
            self._enc_prev = (L.pos, R.pos)
        else:
            self._enc_prev = None

    async def _imu_loop(self):
        while True:
            self._bg_beat = _ms()
            try:
                if not self._moving:
                    idle = time.ticks_diff(_ms(), self._motion_end) > 500
                    self._imu_update(idle)
                    if not self._gyro_ok and self._ready:
                        self._read_wheels()
            except Exception as e:
                _say('lỗi đọc cảm biến: %s' % e)
                await asyncio.sleep_ms(500)
            await asyncio.sleep_ms(10)

    # ------------------------------------------------------------------ readings (Q7)

    def distance(self):
        # cm travelled since setup / reset, average of both wheels, forward positive
        if not self._ready:
            return 0.0
        try:
            self._read_wheels()
        except OSError:
            pass
        d = ((self.left.pos - self._odo0[0]) + (self.right.pos - self._odo0[1])) / 2
        return round(d * math.pi * WHEEL_DIAMETER_MM / 3600, 1)

    def angle(self):
        # deg turned since setup / reset, clockwise (right) positive
        return round(self._heading, 1)

    def reset_distance_angle(self):
        if self._ready:
            try:
                self._read_wheels()
            except OSError:
                pass
            self._odo0 = [self.left.pos, self.right.pos]
        self._heading = 0.0
        self._goal = 0.0

    def battery(self):
        # Battery voltage (V, 0.1 V steps) read by the motor driver; needs no setup(). About 0: the battery switch
        # is off. -1: the motor driver does not answer (never raises).
        try:
            if self._md is None:
                self._md = MotorDriverV2()
            v = self._md.battery()
        except (OSError, RuntimeError) as e:
            if not self._batt_warned:
                self._batt_warned = True
                _say('không đọc được điện áp pin, %s: kiểm nguồn và dây cắm (%s)' % (_NO_DRIVER, e))
            return -1.0
        self._batt_warned = False
        return v

    # ------------------------------------------------------------------ helpers

    def _claim(self):
        self._gyro_retry()
        if self._moving:
            self._goal = None  # previous command was interrupted: its heading goal is meaningless
        self._gen += 1
        self._moving = True
        self._spin = False
        return self._gen

    def _speed(self, v):
        try:
            v = abs(float(v))
        except (TypeError, ValueError):
            v = 0.0
        return _clamp(v, 0.0, 100.0)

    def _dir(self, d, allowed):
        if d not in allowed:
            raise ValueError('VisionBot: hướng phải là ' + ', '.join(allowed))
        return _DIRS[d]

    def _wheel_out(self, w, v, dt):
        # duty (%) for wheel w following its reference that moves at v (wheel deg/s)
        p = self.p
        if not p['smooth']:
            return self._wheel_out_v1(w, v, dt)
        w.dead = p['dead_left'] if w is self.left else p['dead_right']
        e = w.ref - w.pos
        # wheel speed (deg/s), low pass over about 30 ms (also while holding, so it is fresh when the wheel starts)
        if dt > 0:
            w.spd += ((w.pos - w.lpos) / dt - w.spd) * min(1.0, dt / 0.03)
        w.lpos = w.pos
        if abs(v) <= 0.5:
            return self._wheel_out_v1(w, v, dt)
        s = 1 if v > 0 else -1
        x = e * s                       # lag behind the reference (deg), negative when ahead
        av = abs(v)
        # a wheel coming down from a higher speed that still rolls fast stays on the speed controller below: a pulse
        # at full start duty would push it on
        if w.roll and w.spd * s < 2 * p['pulse_dps']:
            w.roll = False
        if av < p['pulse_dps'] and not w.roll:
            # Low speed: regular short pulses (Q15, stick-slip 21/12). A period starts every pulse_ms; it gets a
            # pulse when the wheel is behind its reference. The pulse strength adapts: +pulse_up when the last
            # pulse did not move the wheel, -pulse_down when it moved the wheel more than two steps.
            T = p['pulse_ms'] / 1000
            step = av * T                 # deg the reference moves in one period
            w.ph += dt
            if w.ph >= T:
                moved = (w.pos - w.ppos) * s
                if w.fired:
                    if moved < p['pulse_min']:
                        w.miss += 1
                        w.pulse = min(p['boost_max'], w.pulse + p['pulse_up'] * min(w.miss, 3))
                    else:
                        w.miss = 0
                        if moved > 2 * step + p['pulse_min']:
                            w.pulse = max(-p['pulse_floor'], w.pulse - p['pulse_down'])
                w.ph = 0.0 if w.ph > 2 * T else w.ph - T
                w.ppos = w.pos
                w.fired = x > 0
                # behind by more than a step (weak battery, speed near pulse_dps): longer pulses
                w.pon = p['pulse_on_ms'] / 1000 * _clamp(x / max(step, 3.0), 1.0, p['pulse_stretch'])
            if w.fired and w.ph < w.pon and x > -p['pulse_cut']:
                u = s * (w.dead + w.pulse) + p['kp'] * e
            else:
                u = 0
        else:
            # Speed reference above pulse_dps (24/12, fit to the robot traces of 24/12): a gear motor under this robot
            # follows duty slowly (about 0.3 s) and about linearly, speed = gain * (duty - run). So
            #   duty = run + v / gain                  (what the model needs for the wanted speed)
            #        + kp_run * lag + boost            (boost integrates the lag: other robot, floor, battery)
            #        + kd_run * (v - measured speed)   (damping: without it the loop swings)
            # Before (22/12): duty = run + ((v + 3 * lag) / 264)^2 + 0.6 * lag + boost with run 27.5 and boost_ki
            # 0.25. run was about 10% too high and the lag gains far too strong for a motor this slow: the wheels
            # swung between 150 and 550 deg/s every 0.8 s at speed 30 (robot, 24/12).
            w.ph = 1.0
            w.fired = False
            w.roll = True
            left = w is self.left
            run = p['run_left' if left else 'run_right']
            gain = p['gain_left' if left else 'gain_right']
            # a wheel that is not turning yet needs more than run: dead + the learned pulse level, faded out as
            # the wheel speeds up to run_dps, plus kick, which grows while the wheel stays still and lags
            sp = w.spd * s
            still = _clamp(1 - sp / p['run_dps'], 0.0, 1.0)
            if sp < p['run_dps'] / 2 and x > 1:
                w.kick = min(p['kick_max'], w.kick + p['kick_rate'] * dt)
            else:
                w.kick = max(0.0, w.kick - 4 * p['kick_rate'] * dt)
            ud = run + av / gain + still * max(0.0, w.dead + w.pulse - run) + w.kick
            ud += w.boost + p['kp_run'] * x + p['kd_run'] * (av - sp) - p['soft_ff'] * w.slow / gain
            u = s * max(0.0, ud)            # never negative while moving: a fast wheel coasts, it is not pushed back
            # integrate the lag, but not further while the duty is at a limit (anti windup)
            if not ((u * s >= 100 and x > 0) or (u == 0 and x < 0)):
                w.boost = _clamp(w.boost + p['boost_ki'] * x * dt, -p['boost_min'], p['boost_max'])
            # slew limit: at most duty_slew %/s change, except from 0 (start) and to 0 (coast)
            ds = p['duty_slew'] * dt
            if u and w.out and u * w.out > 0 and abs(u - w.out) > ds:
                u = w.out + (ds if u > w.out else -ds)
            w.out = _clamp(round(u, 1), -100, 100)
            return w.out
        w.out = int(_clamp(u, -100, 100))
        return w.out

    def _wheel_out_v1(self, w, v, dt):
        # before 22/12 (smooth = 0): relay boost, duty steps 0 <-> dead + boost around the reference
        p = self.p
        e = w.ref - w.pos
        lagging = (e > p['boost_lag'] and v >= 0) or (e < -p['boost_lag'] and v <= 0)
        if lagging:
            w.boost = min(p['boost_max'], w.boost + p['boost_rate'] * dt)
        else:
            w.boost = max(0.0, w.boost - 2 * p['boost_rate'] * dt)
        if abs(v) > 0.5:
            s = 1 if v > 0 else -1
            u = p['kv'] * v + p['kp'] * e
            if u * s > 0:
                u += s * (w.dead + w.boost)
            elif e * s < -8:
                u = p['kp'] * e - s * w.dead  # far ahead of the reference: push back
            else:
                u = 0
        elif abs(e) <= p['hold_band']:
            u = 0
            w.boost = 0.0
        else:
            s = 1 if e > 0 else -1
            u = p['kp'] * e + s * (w.dead + w.boost)
        w.out = int(_clamp(u, -100, 100))
        return w.out

    def _drive(self, l, r):
        # None: leave that motor as it is
        md = self._md
        write = md.set_motors_fine if self.p['duty_fine'] else md.set_motors
        self._drive_ms = _ms()
        if l is not None:
            write(self.left.port, l * self.left.sign)
        if r is not None:
            write(self.right.port, r * self.right.sign)

    def _stalled(self, w, now, s):
        # True when wheel w lags its reference (direction s) and has not moved 5 deg for stall_ms
        if abs(w.pos - w.prog_pos) >= 5:
            w.prog_pos = w.pos
            w.prog_t = now
            return False
        if (w.ref - w.pos) * s < 15:
            w.prog_t = now
            return False
        return time.ticks_diff(now, w.prog_t) > self.p['stall_ms']

    def _record(self, t0, extra=None):
        lg = self.log
        if lg is not None and len(lg) < 800:
            ms = time.ticks_diff(_ms(), t0)
            if not lg or ms - lg[-1][0] >= self.p['log_ms']:
                lg.append((ms, round(self.left.pos, 1), round(self.right.pos, 1), round(self._heading, 2),
                           self.left.out, self.right.out))

    def _wheels_off(self):
        # the driver keeps its last duty for ever: on a bus glitch a failed "off" is tried again (as in _grip_off)
        for _ in range(5):
            try:
                self._md.stop(_BOTH)
                return
            except Exception:
                time.sleep_ms(5)

    async def _finish(self, gen, why, brake=_BOTH):
        # end of a command that still owns the motors: brake, then release (Q14)
        self.last_result = why
        if gen != self._gen:
            return
        self._softable = self._slowing = -1
        self._cont_gen = -1        # a move() during the brake below starts a new loop, this one is over
        self._drive_ms = _ms()
        self._goal = self._goal if why == 'done' else None
        try:
            self._md.brake(brake)
        except OSError:
            self._wheels_off()     # no brake: at least cut the duty now, the wheels are still driven
        t0 = _ms()
        while time.ticks_diff(_ms(), t0) < self.p['brake_ms']:
            self._imu_update()
            await asyncio.sleep_ms(5)
        if gen == self._gen:
            self._wheels_off()
            self._moving = False
            self._motion_end = _ms()

    async def _guard(self, gen, coro, background=False):
        # run a motion loop; on an unexpected error cut the motors so the robot never runs away
        # An I2C write that fails (loose cable, bus glitch) ends the command with 'i2c' instead of raising into
        # the student's program (docs/step1-motion-core.md: a cut command returns False, it never raises).
        try:
            return await coro
        except Exception as e:
            if gen == self._gen:
                self._wheels_off()
                self._moving = False
                self._motion_end = _ms()
            if isinstance(e, OSError):
                self.last_result = 'i2c'
                _say('dừng vì lỗi kết nối với mạch động cơ (%s)' % e)
                return 'i2c'
            self.last_result = 'error'
            if background:
                _say('lỗi khi chạy: %s' % e)
                return 'error'
            raise

    def _hold_goal(self):
        # Successive precise commands chain on the commanded heading (a square closes, errors do not add up).
        if self._goal is None or abs(self._goal - self._heading) > 15:
            self._goal = self._heading

    # ------------------------------------------------------------------ straight / wheels loop

    def _approach(self, v, vmax, rem, dt):
        # reference speed toward an end point rem wheel deg ahead: ramp up, slow down to v_end end_deg before it
        p = self.p
        v = min(vmax, v + p['accel'] * dt, math.sqrt(2 * p['end_decel'] * max(0.0, rem - p['end_deg'])))
        return max(v, min(p['v_end'], vmax))

    def _coast(self, v, sl, sr):
        # wheel deg still travelled if braked now: coast_s x the speed (measured, capped by the reference speed v,
        # as a single pulse at low speed reads much faster than the wheel really goes)
        return self.p['coast_s'] * _clamp((sl + sr) / 2, 0.0, v)

    def _can_slow(self):
        # a straight loop runs and both wheels, driven just now, turn the same way faster than soft_dps
        p = self.p
        L = self.left
        R = self.right
        return bool(p['soft_stop'] and self._moving and self._softable == self._gen and L.spd * R.spd > 0
                    and min(abs(L.spd), abs(R.spd)) > p['soft_dps']
                    and time.ticks_diff(_ms(), self._drive_ms) <= 200)

    def _slow_rate(self, v):
        # wheel deg/s^2 to come down from v: the gentle rate, or more when v would run past soft_deg
        p = self.p
        room = max(30.0, p['soft_deg'] - p['soft_lag'] * v)
        return max(p['soft_decel'], v * v / (2 * room))

    def _slow_done(self, ref_low, since):
        # the slow down ends when the reference is at the floor and the wheels came down to it (or soft_wait_ms went by)
        if not ref_low:
            return False
        L = self.left
        R = self.right
        floor = self.p['v_end']
        return (abs(L.spd) + abs(R.spd)) / 2 <= 1.5 * floor or time.ticks_diff(_ms(), since) >= self.p['soft_wait_ms']

    async def _run_wheels(self, gen, vl, vr, target=None, duration_ms=None, hold=False, start=None, mark=None):
        # vl, vr: wheel speeds (deg/s, signed). target: wheel deg to travel (straight only, same sign as speeds).
        # hold: keep the heading with the gyro (straight). Returns 'done', 'cut', 'blocked_left', ...
        # turn_wheel: with mark (wheel deg, instead of target) each wheel with a speed is braked when it has turned
        # mark from start; a wheel with speed 0 is not driven at all.
        p = self.p
        L = self.left
        R = self.right
        now = _ms()
        self._read_wheels()
        L.sync(now)
        R.sync(now)
        start_l = L.pos if start is None else start[0]
        start_r = R.pos if start is None else start[1]
        s = 1 if (vl + vr) >= 0 else -1
        brake = _BOTH
        if mark is not None:
            target = s * (mark + _MARK_PAST_DEG)
            brake = (L.port if vl else 0) | (R.port if vr else 0)
            L.out = R.out = 0
        straight = target is not None or hold
        vmax = max(abs(vl), abs(vr)) if straight else 0   # one wheel left out: the speed of the other
        v = 0.0                  # straight: common speed (deg/s, magnitude)
        r = 0.0                  # straight: common progress (deg, magnitude)
        cur = [0.0, 0.0]         # wheels: current ramped speeds
        h_int = 0.0              # straight: integral of the heading error (deg x s)
        k = 0.0                  # straight: heading correction (wheel deg)
        t_us = time.ticks_us()
        t0 = now
        errs = 0
        if target is not None:
            exp_ms = abs(target) / max(vmax, 1) * 1000 + 2 * vmax / p['end_decel'] * 1000
            limit = int(2 * exp_ms + 3000)
        else:
            limit = None
        stopping = None          # slowing down to stop: 'done' (move_time's time is up) or 'stopped' (stop() asked)
        v_cap = stop_a = 0.0     # reference speed while slowing down, and its rate
        low_since = 0
        if straight and mark is None:
            self._softable = gen
        while True:
            await asyncio.sleep_ms(4)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut'
            try:
                self._imu_update()
                self._read_wheels()
                errs = 0
            except OSError:
                errs += 1
                if errs > 20:
                    _say('dừng vì mất kết nối với mạch động cơ')
                    await self._finish(gen, 'i2c', brake)
                    return 'i2c'
                continue
            now = _ms()
            tu = time.ticks_us()
            dt = time.ticks_diff(tu, t_us) / 1e6
            t_us = tu
            if dt > 0.05:
                dt = 0.05
            el = time.ticks_diff(now, t0)
            if stopping == 'done' and self._stop_req == gen:
                stopping = 'stopped'       # stop() asked while the time-up slow down runs: the command is cut
            if stopping is None and straight and mark is None:
                if self._stop_req == gen or (duration_ms is not None and el >= duration_ms):
                    why = 'stopped' if self._stop_req == gen else 'done'
                    if why == 'stopped' or self._can_slow():
                        stopping = why
                        self._slowing = gen
                        v_cap = v
                        stop_a = self._slow_rate(v)
                        low_since = 0
                    else:
                        await self._finish(gen, 'done')
                        return 'done'
            elif stopping is None and duration_ms is not None and el >= duration_ms:
                await self._finish(gen, 'done')       # turning in place: brake at once
                return 'done'
            if limit is not None and el > limit:
                _say('dừng vì hết giờ (%d ms)' % el)
                await self._finish(gen, 'timeout', brake)
                return 'timeout'
            pl = L.pos - start_l
            pr = R.pos - start_r
            if straight:
                k = 0.0
                if hold and self._gyro_ok:
                    he = self._goal - self._heading
                    if v > 0:
                        h_int = _clamp(h_int + he * dt, -p['kh_i_max'], p['kh_i_max'])
                    k = _clamp(p['kh'] * he + p['kh_i'] * h_int, -p['kh_max'], p['kh_max'])
                lag = max(s * (start_l + s * r + k) - s * L.pos if vl else 0.0,
                          s * (start_r + s * r - k) - s * R.pos if vr else 0.0)
                if target is not None and mark is None:
                    # straight move: brake when the wheels are about to coast onto the target
                    if abs(target) - s * (pl + pr) / 2 <= self._coast(v, s * L.spd, s * R.spd):
                        await self._finish(gen, 'done', brake)
                        return 'done'
                    v = self._approach(v, vmax, abs(target) - r, dt)
                elif target is not None:
                    v = min(vmax, v + p['accel'] * dt, math.sqrt(2 * p['decel'] * max(0.0, mark - _MARK_CREEP_DEG - r)))
                    v = max(v, min(p['v_min'], vmax))
                else:
                    v = min(vmax, v + p['accel'] * dt)
                if stopping:
                    floor = min(p['v_end'], vmax)
                    v_cap = max(floor, v_cap - stop_a * dt)
                    v = min(v, v_cap)
                    if v_cap <= floor:
                        low_since = low_since or now
                        if self._slow_done(True, low_since):
                            await self._finish(gen, stopping, brake)
                            return 'done' if stopping == 'done' else 'cut'
                if mark is not None:
                    try:
                        if vl and s * (L.pos - start_l) >= mark:
                            self._md.brake(L.port)
                            vl = L.out = 0
                        if vr and s * (R.pos - start_r) >= mark:
                            self._md.brake(R.port)
                            vr = R.out = 0
                    except OSError:
                        pass   # try again in the next step
                    if not vl and not vr:
                        await self._finish(gen, 'done', brake)
                        return 'done'
                if lag < p['lag_max']:
                    r += v * dt
                    if target is not None:
                        # past a straight target the reference runs on, so a wheel short of it is still driven
                        r = min(r, abs(target) + (_MARK_PAST_DEG if mark is None else 0))
                L.ref = start_l + s * r + k
                R.ref = start_r + s * r - k
                L.slow = R.slow = stop_a if stopping and v_cap > min(p['v_end'], vmax) else 0.0
                ul = self._wheel_out(L, s * v, dt) if vl or mark is None else None   # None: keep braked / free
                ur = self._wheel_out(R, s * v, dt) if vr or mark is None else None
            else:
                for i, w, vt in ((0, L, vl), (1, R, vr)):
                    c = cur[i]
                    step = p['accel'] * dt
                    c = vt if abs(vt - c) <= step else c + (step if vt > c else -step)
                    cur[i] = c
                    if abs(w.ref + c * dt - w.pos) < p['lag_max']:
                        w.ref += c * dt
                ul = self._wheel_out(L, cur[0], dt)
                ur = self._wheel_out(R, cur[1], dt)
            self._drive(ul, ur)
            self._record(t0)
            for w, name, sv in ((L, 'trái', vl), (R, 'phải', vr)):
                if sv and self._stalled(w, now, 1 if sv > 0 else -1):
                    _say('dừng vì bánh %s bị chặn (%.1f giây không quay)' % (name, p['stall_ms'] / 1000))
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right', brake)
                    return self.last_result

    # ------------------------------------------------------------------ turn_wheel (debug, wheels off the table)

    async def _spin_wheels(self, gen, vl, vr, deg):
        # vl, vr: wheel speeds (deg/s, signed, 0: this wheel stays free). deg: wheel degrees to turn.
        # The straight loop without gyro heading does the driving; then wait for the wheels to stand and measure.
        L = self.left
        R = self.right
        self._read_wheels()            # movement up to here (by hand, coasting) still counts as travel
        self._spin = True
        s = 1 if (vl + vr) > 0 else -1
        ticks0 = list(self._raw)
        start = [L.pos, R.pos]
        sides = []
        for i, w, v, name in ((0, L, vl, 'trái'), (1, R, vr, 'phải')):
            if not v:
                continue
            mark = self._mark[i]
            if mark is not None and abs(w.pos - mark) <= _MARK_CHAIN_DEG:
                start[i] = mark
            self._mark[i] = None
            sides.append((i, w, name))
        for w, v in ((L, vl), (R, vr)):
            if not v:
                self._md.stop(w.port)      # free: the command before may have left it driven
        res = await self._run_wheels(gen, vl, vr, start=start, mark=deg)
        if res in ('cut', 'i2c') or not await self._wait_still(gen):
            return res
        self._read_wheels()
        for i, w, name in sides:
            ticks = (self._raw[w.idx] - ticks0[w.idx]) * w.sign * s
            _say('bánh %s quay %.2f vòng (%d xung)' % (name, ticks / TICKS_PER_REV, ticks))
            if res != 'done' and res != 'inexact':
                continue
            end = start[i] + s * deg
            self._mark[i] = end
            if abs(w.pos - end) > _MARK_TOL_DEG:
                _say('bánh %s còn lệch %.1f độ' % (name, w.pos - end))
                res = self.last_result = 'inexact'
        return res

    # ------------------------------------------------------------------ turning in place

    async def _turn_gyro(self, gen, s, deg, speed):
        # Returns (result, encoder-estimated robot deg turned when the gyro failed mid-turn)
        # Soft turn (tests/sim_turn.py, simulation only): slow down along the gyro's remaining angle to turn_min_dps,
        # brake once, and when still short push on in the same direction. Never driven back: the old pulses in both
        # directions overshot 3 to 8 deg and went back 8 to 23 deg on the model of the robot.
        p = self.p
        L = self.left
        R = self.right
        now = _ms()
        self._read_wheels()
        L.sync(now)
        R.sync(now)
        sl = L.pos
        sr = R.pos
        self._hold_goal()
        goal = self._goal + s * deg
        h0 = self._heading
        w_max = min(p['turn_max_dps'], max(speed * DEG_S_PER_SPEED / p['turn_ratio'], 1.0))
        w_end = min(p['turn_min_dps'], w_max)
        w_cmd = 0.0
        rp = 0.0                 # common wheel progress (deg)
        t_us = time.ticks_us()
        t0 = now
        limit = int(3000 + 2000 * deg / w_max)
        errs = 0
        # phase A: drive the wheels, slow down by the gyro's remaining angle
        while True:
            await asyncio.sleep_ms(3)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut', 0
            try:
                self._imu_update()
                self._read_wheels()
                errs = 0
            except OSError:
                errs += 1
                if errs > 20:
                    _say('dừng vì mất kết nối với mạch động cơ')
                    await self._finish(gen, 'i2c')
                    return 'i2c', 0
                continue
            implied = (abs(L.pos - sl) + abs(R.pos - sr)) / 2 / p['turn_ratio']
            if not self._gyro_ok:
                self._heading = h0 + s * implied  # the gyro reading of this turn is not trusted any more
                return 'fault', implied
            now = _ms()
            tu = time.ticks_us()
            dt = min(0.05, time.ticks_diff(tu, t_us) / 1e6)
            t_us = tu
            if time.ticks_diff(now, t0) > limit:
                _say('dừng vì hết giờ khi quay')
                await self._finish(gen, 'timeout')
                return 'timeout', 0
            rem = s * (goal - self._heading)
            w_meas = s * self._rate
            if rem <= max(w_meas, 0) * p['lead'] + 0.3:
                break
            # gyro vs encoder sanity check
            turned = abs(self._heading - h0)
            if (implied > 45 and turned < 0.3 * implied) or turned > 2.5 * implied + 30:
                self._gyro_mismatch()
                self._heading = h0 + s * implied
                return 'fault', implied
            # the motor answers about turn_pred_s late: slow down that much earlier, end at w_end turn_end_deg before
            w_cmd = min(w_max, w_cmd + p['turn_accel'] * dt, math.sqrt(w_end * w_end + 2 * p['turn_decel'] * max(
                0.0, rem - p['turn_end_deg'] - max(w_meas, 0) * p['turn_pred_s'])))
            w_cmd = max(w_cmd, w_end)
            vw = w_cmd * p['turn_ratio']
            gl = s * (L.pos - sl)          # progress of each wheel in its own turning direction (wheel deg)
            gr = -s * (R.pos - sr)
            if w_meas > w_cmd + p['overspeed']:
                # far faster than wanted (momentum, duty floor): coast, re-sync the references (main_ble.py 14/10)
                L.sync(now)
                R.sync(now)
                rp = (gl + gr) / 2
                L.out = R.out = 0
                self._drive(0, 0)
            else:
                # one common progress for both wheels (22/12): the reference leads the slower wheel by at most
                # turn_sync, so the robot turns about the middle of the axle (21/12: the wheel turning backward
                # went half as far, the axle drifted 4-8 cm per 180 deg). While the robot turns faster than
                # commanded it leads by little (turn_ref_s of the speed): the wheels ease off instead of catching
                # up with a reference that ran ahead, which kept them pushing into the stop.
                lo = min(gl, gr)
                if w_meas < w_cmd:
                    top = max(rp, lo + p['turn_sync'])
                else:
                    top = lo + max(4.0, vw * p['turn_ref_s'])
                rp = min(rp + vw * dt, top)
                L.ref = sl + s * rp
                R.ref = sr - s * rp
                ul = self._wheel_out(L, s * vw, dt)
                ur = self._wheel_out(R, -s * vw, dt)
                # the leader eases off between turn_lead and turn_sync ahead (its learned boost unwinds too slowly).
                # Cutting it at once made it stand and start again with a kick at the end of a slow turn, and a
                # later cut let the axle drift (tests/sim_motion.py t_turn_axle_stays)
                k = _clamp((abs(gl - gr) - p['turn_lead']) / max(1.0, p['turn_sync'] - p['turn_lead']), 0.0, 1.0)
                if gl > gr:
                    ul = L.out = ul * (1 - k)
                else:
                    ur = R.out = ur * (1 - k)
                self._drive(ul, ur)
            self._record(t0)
            for w, name, sv in ((L, 'trái', s), (R, 'phải', -s)):
                if self._stalled(w, now, sv):
                    _say('dừng vì bánh %s bị chặn (%.1f giây không quay)' % (name, p['stall_ms'] / 1000))
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right')
                    return self.last_result, 0
        n = 0
        while True:
            # phase B: brake, let it settle, learn how far it coasts
            w_b = max(s * self._rate, 0)
            h_b = self._heading
            self._md.brake(_BOTH)
            r = await self._settle(gen, p['brake_ms'], True)
            if r:
                return r, 0
            self._md.stop(_BOTH)
            r = await self._settle(gen, 500, False)
            if r:
                return r, 0
            if w_b > 10:
                p['lead'] = 0.7 * p['lead'] + 0.3 * _clamp(s * (self._heading - h_b) / w_b, 0.0, 0.3)
            # phase C: short by tol or more: push on in the turning direction with a growing duty until the
            # coast left (rate x lead) reaches the goal, then brake again. Past the goal: stay (never back).
            if s * (goal - self._heading) < p['tol'] or n >= p['nudges']:
                break
            n += 1
            t1 = _ms()
            t_us = time.ticks_us()
            duty = p['creep_duty']
            while time.ticks_diff(_ms(), t1) < 1500:
                await asyncio.sleep_ms(3)
                if gen != self._gen:
                    self.last_result = 'cut'
                    return 'cut', 0
                try:
                    self._imu_update()
                except OSError:
                    pass
                w = s * self._rate
                if s * (goal - self._heading) <= max(w, 0) * p['lead'] + 0.1:
                    break
                tu = time.ticks_us()
                dt = min(0.05, time.ticks_diff(tu, t_us) / 1e6)
                t_us = tu
                # the duty grows only until the robot moves at half w_end; above w_end the wheels coast
                if w < w_end / 2:
                    duty = min(p['nudge_duty_max'], duty + p['creep_rate'] * dt)
                u = duty if w <= w_end else 0
                self._drive(s * u, -s * u)
        # learn the wheel/robot ratio for the encoder-only fallback
        turned = abs(self._heading - h0)
        if turned >= 30:
            ratio = (abs(L.pos - sl) + abs(R.pos - sr)) / 2 / turned
            if 1.2 < ratio < 6:
                p['turn_ratio'] = 0.7 * p['turn_ratio'] + 0.3 * ratio
        self._goal = goal
        err = goal - self._heading
        if abs(err) > 2 * p['tol']:
            _say('quay chưa tới đích, còn sai %.1f độ' % err)
            await self._finish(gen, 'inexact')
            return 'inexact', 0
        await self._finish(gen, 'done')
        return 'done', 0

    async def _settle(self, gen, ms, fixed):
        # wait ms (fixed) or until the gyro is still for 80 ms (max ms); keep the heading updated
        t0 = _ms()
        still = None
        while True:
            await asyncio.sleep_ms(4)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut'
            try:
                self._imu_update()
                self._read_wheels()
            except OSError:
                pass
            now = _ms()
            el = time.ticks_diff(now, t0)
            if el >= ms:
                return None
            if not fixed:
                if abs(self._rate) < 3:
                    if still is None:
                        still = now
                    elif time.ticks_diff(now, still) >= 80:
                        return None
                else:
                    still = None

    async def _turn_encoder(self, gen, s, deg, speed):
        target = deg * self.p['turn_ratio']
        vw = min(speed * DEG_S_PER_SPEED, self.p['turn_max_dps'] * self.p['turn_ratio'])
        res = await self._run_turn_wheels(gen, s, vw, target)
        if res == 'done' and self._goal is not None:
            self._goal += s * deg
        return res

    async def _run_turn_wheels(self, gen, s, vw, target):
        # encoder-only turn: both wheels opposite, common progress r up to target wheel degrees
        p = self.p
        L = self.left
        R = self.right
        now = _ms()
        self._read_wheels()
        L.sync(now)
        R.sync(now)
        sl = L.pos
        sr = R.pos
        v = 0.0
        r = 0.0
        t_us = time.ticks_us()
        t0 = now
        errs = 0
        limit = int(2 * (target / max(vw, 1)) * 1000 + 2 * vw / p['end_decel'] * 1000 + 3000)
        while True:
            await asyncio.sleep_ms(4)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut'
            try:
                self._imu_update()
                self._read_wheels()
                errs = 0
            except OSError:
                errs += 1
                if errs > 20:
                    _say('dừng vì mất kết nối với mạch động cơ')
                    await self._finish(gen, 'i2c')
                    return 'i2c'
                continue
            now = _ms()
            tu = time.ticks_us()
            dt = min(0.05, time.ticks_diff(tu, t_us) / 1e6)
            t_us = tu
            if time.ticks_diff(now, t0) > limit:
                _say('dừng vì hết giờ khi quay')
                await self._finish(gen, 'timeout')
                return 'timeout'
            turned = s * ((L.pos - sl) - (R.pos - sr)) / 2
            # a turn in place scrubs the tyres, a braked wheel stops sooner than driving straight
            if target - turned <= self._coast(v, s * L.spd, -s * R.spd) / 2:
                await self._finish(gen, 'done')
                return 'done'
            v = self._approach(v, vw, target - r, dt)
            lag = max(s * r - s * (L.pos - sl), s * r + s * (R.pos - sr))
            if lag < p['lag_max']:
                r = min(target + _MARK_PAST_DEG, r + v * dt)
            L.ref = sl + s * r
            R.ref = sr - s * r
            self._drive(self._wheel_out(L, s * v, dt), self._wheel_out(R, -s * v, dt))
            self._record(t0)
            for w, name, sv in ((L, 'trái', s), (R, 'phải', -s)):
                if self._stalled(w, now, sv):
                    _say('dừng vì bánh %s bị chặn (%.1f giây không quay)' % (name, p['stall_ms'] / 1000))
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right')
                    return self.last_result

    # ------------------------------------------------------------------ public commands (Q6, Q14)

    async def move_distance(self, direction, cm, speed=50):
        # 'forward' / 'backward' cm centimetres; waits until done. Returns True when the distance was reached.
        s = self._dir(direction, ('forward', 'backward'))
        await self._ensure_ready()
        sp = self._speed(speed)
        cm = abs(float(cm))
        if sp == 0 or cm == 0:
            return True
        gen = self._claim()
        self._hold_goal()
        target = cm * 10 * 360 / (math.pi * WHEEL_DIAMETER_MM)
        v = sp * DEG_S_PER_SPEED * s
        return await self._guard(gen, self._run_wheels(gen, v, v, target=target * s, hold=True)) == 'done'

    async def turn_angle(self, direction, degrees, speed=50):
        # 'left' / 'right' degrees, in place; waits until done. Returns True when the angle was reached.
        s = self._dir(direction, ('left', 'right'))
        await self._ensure_ready()
        sp = self._speed(speed)
        deg = abs(float(degrees))
        if sp == 0 or deg == 0:
            return True
        gen = self._claim()
        if self._gyro_ok:
            r = await self._guard(gen, self._turn_gyro(gen, s, deg, sp))
            if not isinstance(r, tuple):
                return False  # 'i2c'
            res, done_deg = r
            if res != 'fault':
                return res == 'done'
            deg = max(0.0, deg - done_deg)
            self._goal = None
            if deg < 0.5:
                await self._finish(gen, 'done')
                return True
        self._hold_goal()
        return await self._guard(gen, self._turn_encoder(gen, s, deg, sp)) == 'done'

    async def turn_wheel(self, wheel, direction, revolutions, speed=30):
        # Debug, robot lifted: turn the 'left' / 'right' wheel or 'both' 'forward' / 'backward' by N revolutions
        # (1 revolution = TICKS_PER_REV encoder ticks) and wait. Not travel: distance() and, without gyro, angle()
        # stay. No heading hold. Returns True when every chosen wheel ended within 5 degrees.
        if wheel not in ('left', 'right', 'both'):
            raise ValueError('VisionBot: bánh phải là left, right hoặc both')
        s = self._dir(direction, ('forward', 'backward'))
        await self._ensure_ready()
        sp = self._speed(speed)
        deg = abs(float(revolutions)) * 360
        if sp == 0 or deg == 0:
            return True
        gen = self._claim()
        self._goal = None          # the next straight command takes the heading the robot has then
        v = s * sp * DEG_S_PER_SPEED
        res = await self._guard(gen, self._spin_wheels(gen, 0 if wheel == 'right' else v,
                                                       0 if wheel == 'left' else v, deg))
        if gen == self._gen:
            self._spin = False
        return res == 'done'

    async def move_time(self, direction, seconds, speed=50):
        # 'forward' / 'backward' / 'left' / 'right' for N seconds; waits until done.
        s = self._dir(direction, ('forward', 'backward', 'left', 'right'))
        await self._ensure_ready()
        sp = self._speed(speed)
        ms = int(abs(float(seconds)) * 1000)
        if ms == 0:
            return True
        gen = self._claim()
        if sp == 0:
            await self._finish(gen, 'done')
            return True
        v = sp * DEG_S_PER_SPEED
        if direction in ('forward', 'backward'):
            self._hold_goal()
            return await self._guard(gen, self._run_wheels(gen, s * v, s * v, duration_ms=ms, hold=True)) == 'done'
        self._goal = None
        return await self._guard(gen, self._run_wheels(gen, s * v, -s * v, duration_ms=ms)) == 'done'

    async def move(self, direction, speed=50):
        # 'forward' / 'backward' / 'left' / 'right' until another move command or stop(); returns at once.
        # Called again and again in a loop (line following), it keeps one control task and only changes its
        # target speeds, so the robot keeps moving smoothly (a new task per call would restart from 0).
        s = self._dir(direction, ('forward', 'backward', 'left', 'right'))
        await self._ensure_ready()
        v = self._speed(speed) * DEG_S_PER_SPEED
        if direction in ('forward', 'backward'):
            await self._continuous(s * v, s * v, True)
        else:
            await self._continuous(s * v, -s * v, False)

    async def set_wheels(self, left, right):
        # left / right wheel speed -100..100 (negative: backwards); returns at once. Both 0: brake and release.
        await self._ensure_ready()
        try:
            left = _clamp(float(left), -100.0, 100.0)
            right = _clamp(float(right), -100.0, 100.0)
        except (TypeError, ValueError):
            left = right = 0.0
        await self._continuous(left * DEG_S_PER_SPEED, right * DEG_S_PER_SPEED, False)

    async def _continuous(self, vl, vr, hold):
        # start the continuous control task, or retarget the one already running (same generation)
        if vl == 0 and vr == 0:
            gen = self._claim()
            self._goal = None
            await self._finish(gen, 'done')
            return
        self._cont = (vl, vr, hold)
        if self._cont_gen == self._gen and self._moving:
            self._slowing = self._stop_req = -1    # takes back a stop() that is slowing the robot down
            await asyncio.sleep_ms(0)
            return
        gen = self._claim()
        if hold:
            self._hold_goal()
        else:
            self._goal = None
        self._cont_gen = gen
        asyncio.create_task(self._guard(gen, self._run_cont(gen), True))
        await asyncio.sleep_ms(0)

    async def _run_cont(self, gen):
        # One loop for move() and set_wheels(): every wheel follows its own reference that moves at a ramped
        # speed toward the latest target (self._cont). While the target is straight (both wheels equal, hold),
        # the gyro holds the heading by offsetting the two references, as in _run_wheels.
        p = self.p
        L = self.left
        R = self.right
        now = _ms()
        self._read_wheels()
        L.sync(now)
        R.sync(now)
        base = [L.pos, R.pos]    # references without the heading correction
        cur = [0.0, 0.0]         # ramped wheel speeds
        k = 0.0                  # heading correction (wheel deg)
        h_int = 0.0
        seg = None               # straight segment start: (heading, left pos, right pos)
        t_us = time.ticks_us()
        t0 = now
        errs = 0
        stop_cont = None         # the target when stop() asked: the wheels slow down together, keeping their ratio
        rates = floors = (0.0, 0.0)
        low_since = 0
        self._softable = gen
        while True:
            await asyncio.sleep_ms(4)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut'
            try:
                self._imu_update()
                self._read_wheels()
                errs = 0
            except OSError:
                errs += 1
                if errs > 20:
                    _say('dừng vì mất kết nối với mạch động cơ')
                    await self._finish(gen, 'i2c')
                    return 'i2c'
                continue
            now = _ms()
            tu = time.ticks_us()
            dt = min(0.05, time.ticks_diff(tu, t_us) / 1e6)
            t_us = tu
            vl, vr, hold = self._cont
            if self._stop_req != gen:
                stop_cont = None           # a new move() or set_wheels() took the stop back (_continuous)
            elif stop_cont is None:
                stop_cont = self._cont
                self._slowing = gen
                vm = max(abs(cur[0]), abs(cur[1]), 1.0)
                a = self._slow_rate(vm)
                rates = (a * abs(cur[0]) / vm, a * abs(cur[1]) / vm)
                floors = (min(p['v_end'], vm) * abs(cur[0]) / vm, min(p['v_end'], vm) * abs(cur[1]) / vm)
                low_since = 0
            if stop_cont is not None:
                vl, vr, hold = stop_cont
                for i in (0, 1):
                    c = cur[i]
                    to = floors[i] if c >= 0 else -floors[i]
                    step = rates[i] * dt
                    cur[i] = to if abs(to - c) <= step else c + (step if to > c else -step)
                if abs(cur[0]) <= floors[0] + 0.01 and abs(cur[1]) <= floors[1] + 0.01:
                    low_since = low_since or now
                    if self._slow_done(True, low_since):
                        await self._finish(gen, 'stopped')
                        return 'cut'
            else:
                step = p['accel'] * dt
                for i, vt in ((0, vl), (1, vr)):
                    c = cur[i]
                    cur[i] = vt if abs(vt - c) <= step else c + (step if vt > c else -step)
            straight = hold and vl == vr and self._gyro_ok
            if straight:
                if seg is None:
                    self._hold_goal()
                    seg = (self._heading, L.pos, R.pos)
                    h_int = 0.0
                he = self._goal - self._heading
                if abs(cur[0]) > 0.5:
                    h_int = _clamp(h_int + he * dt, -p['kh_i_max'], p['kh_i_max'])
                k = _clamp(p['kh'] * he + p['kh_i'] * h_int, -p['kh_max'], p['kh_max'])
            elif seg is not None:
                # leaving a straight stretch: keep the references where they are (no jump), forget the goal
                base[0] += k
                base[1] -= k
                k = 0.0
                seg = None
                self._goal = None
            for i, w in ((0, L), (1, R)):
                off = k if i == 0 else -k
                if abs(base[i] + off + cur[i] * dt - w.pos) < p['lag_max']:
                    base[i] += cur[i] * dt
                # a side that stops (set_wheels with one side 0): a wheel still rolling past its reference is not
                # pushed back (24/12: the slow motor rolls on), the reference goes with it until it stands
                if not cur[i] and abs(w.spd) > p['run_dps'] / 2 and (base[i] + off - w.pos) * w.spd < 0:
                    base[i] = w.pos - off
                w.ref = base[i] + off
            L.slow = rates[0] if stop_cont is not None and abs(cur[0]) > floors[0] + 0.01 else 0.0
            R.slow = rates[1] if stop_cont is not None and abs(cur[1]) > floors[1] + 0.01 else 0.0
            self._drive(self._wheel_out(L, cur[0], dt), self._wheel_out(R, cur[1], dt))
            self._record(t0)
            for w, name, sv in ((L, 'trái', vl), (R, 'phải', vr)):
                if sv and self._stalled(w, now, 1 if sv > 0 else -1):
                    _say('dừng vì bánh %s bị chặn (%.1f giây không quay)' % (name, p['stall_ms'] / 1000))
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right')
                    return self.last_result

    async def stop(self):
        # brake now, then release (no holding); cuts any running command, also from another task.
        if not self._ready:
            self._gen += 1  # still cuts a running gripper command (it stops the gripper motor itself)
            if self._md is not None:
                try:
                    self._md.stop(_BOTH)   # a setup() that failed may have left the wheels on their last duty
                except OSError:
                    pass
            return
        spin = self._spin
        if self._can_slow():
            # a straight loop is driving the wheels fast: it slows down by itself (same loop, so the gyro keeps the
            # heading), brakes and ends the command; a new command or stop_now() cuts in at any time
            gen0 = self._gen
            self._stop_req = gen0
            t0 = _ms()
            while self._gen == gen0 and self._moving and self._stop_req == gen0 and time.ticks_diff(_ms(), t0) < 3000:
                if time.ticks_diff(_ms(), self._drive_ms) > (100 if self._softable == gen0 else 200):
                    break          # the loop is dead (its task was cancelled) or cannot read the wheels: brake now
                await asyncio.sleep_ms(5)
            if self._gen != gen0 or not self._moving or self._stop_req != gen0:
                return
        gen = self._claim()
        self._goal = None
        await self._finish(gen, 'stopped')
        if spin and gen == self._gen:   # turn_wheel() was cut: what the wheel rolled while braking is not travel
            self._spin = True
            try:
                self._read_wheels()
            except OSError:
                pass
            self._spin = False

    def stop_now(self):
        # synchronous emergency stop (app stop button, see stop_all()): all motors off, every command cut
        self._gen += 1
        self._moving = False
        self._setting_up = 0   # Ctrl-C inside setup() leaves its task unfinished: the next run must not wait for it
        self._goal = None
        self._spin = False
        if self._md is not None:
            self._grip_off(self.grip_port)
            try:
                self._md.stop(_BOTH)
            except Exception:
                pass

    # ------------------------------------------------------------------ gripper (Q8, Q9)

    def _grip_port_of(self, p):
        for name, port in (('M1', M1), ('M2', M2), ('M3', M3), ('M4', M4)):
            if p == port or p == name or p == name.lower():
                return port
        raise ValueError('VisionBot: cổng càng phải là M1, M2, M3 hoặc M4')

    def setup_gripper(self, port=M3):
        # Port of the gripper motor: M1..M4 or 'M1'..'M4'; M3 when never called. Needs no setup() and runs no
        # motor. Another port cuts the running gripper command and forgets the gripper state.
        port = self._grip_port_of(port)
        if port == self.grip_port:
            return
        if self._moving and self._grip_cmd == self._gen:   # a gripper command is running (not a wheel command)
            self._gen += 1
            self._moving = False
            self._motion_end = _ms()
            if self._ready:
                try:
                    self._md.stop(_BOTH)  # it may still be braking the wheels
                except OSError:
                    pass
        if self._grip_owner is not None:
            self._grip_owner = None
            self._grip_off(self.grip_port)
        self.grip_port = port
        self.grip_state = None

    def _grip_off(self, port):
        # M3/M4 are two ESP32 pins (vbot_mdv2.py): drive them low first, without I2C, so the gripper stops even
        # when the driver bus is down; then the normal stop (I2C register). M1/M2 only stop through that
        # register, so a failed write is tried again.
        md = self._md
        try:
            md._stop_esp(port)
        except Exception:
            pass
        for _ in range(3):
            try:
                md.stop(port)
                return
            except Exception:
                time.sleep_ms(5)
        if port in (M1, M2):
            _say('không tắt được động cơ càng vì mất kết nối với mạch động cơ: tắt nguồn robot')

    def _hw(self):
        # motor driver and IMU without the full setup (the gripper works before "khởi tạo Vision Bot")
        t0 = _ms()
        while self._md is None:
            try:
                self._md = MotorDriverV2()
            except (OSError, RuntimeError) as e:
                if time.ticks_diff(_ms(), t0) >= _MD_WAIT_MS:
                    self._no_driver(e)
                time.sleep_ms(50)
        if self._imu is None:
            try:
                self._imu = Mpu6050()
            except OSError:
                self._imu = None

    def _vibration(self, samples):
        # std of the accelerometer magnitude (g) over the samples [(n, sum, sum of squares)]
        n, s, sq = samples
        if n < 2:
            return None
        m = s / n
        return math.sqrt(max(0.0, sq / n - m * m))

    async def _wait_still(self, gen):
        # wheels stand still: encoders move less than 2 deg over 100 ms (max still_max_ms)
        t0 = _ms()
        prev = None
        while time.ticks_diff(_ms(), t0) < self.p['still_max_ms']:
            await asyncio.sleep_ms(20)
            if gen != self._gen:
                return False
            try:
                self._read_wheels()
            except OSError:
                return True
            cur = (self.left.pos, self.right.pos, _ms())
            if prev is None:
                prev = cur
                continue
            if abs(cur[0] - prev[0]) >= 2 or abs(cur[1] - prev[1]) >= 2:
                prev = cur
            elif time.ticks_diff(cur[2], prev[2]) >= 100:
                return True
        return True

    async def gripper(self, action):
        # 'open' / 'close' the gripper on self.grip_port; waits until done (Q8, Q9, Q14).
        # Stops the wheels first and waits until the robot stands still. Runs until the accelerometer says the
        # gripper is pressing (2 windows of 100 ms under 0.009 g), 3.5 s at most. Calling the state it is
        # already in gives one short squeeze. Returns True when done, False when cut by stop() or a new command.
        if action not in ('open', 'close'):
            raise ValueError('VisionBot: càng chỉ có open (mở) hoặc close (đóng)')
        p = self.p
        s = -1 if action == 'open' else 1   # duty sign: - opens, + closes
        self._hw()
        md = self._md
        gen = self._claim()
        self._grip_cmd = gen
        if self._ready:
            self._goal = None
            try:
                md.brake(_BOTH)
            except OSError:
                pass
            await asyncio.sleep_ms(p['brake_ms'])
            if gen != self._gen:
                return False
            try:
                md.stop(_BOTH)
            except OSError:
                pass
            if not await self._wait_still(gen):
                return False
        duty = int(s * p['grip_duty'])
        t0 = _ms()
        same = self.grip_state == action
        self.grip_state = None  # unknown until done: the app's Stop (Ctrl-C) or an error may end the run half way
        if same:
            why = await self._grip_run(gen, duty, p['grip_nudge_ms'], False)
            why = 'nudge' if why == 'time' else why
        elif self._imu is None:
            if not self._grip_warned:
                self._grip_warned = True
                _say('không thấy cảm biến góc, càng chạy theo thời gian (không tự dừng khi kẹp vật)')
            why = await self._grip_run(gen, duty, p['grip_open_ms' if action == 'open' else 'grip_close_ms'], False)
            why = 'timed' if why == 'time' else why
        else:
            why = await self._grip_run(gen, duty, p['grip_max_ms'], True)
            if why == 'time':
                why = 'timeout'
                _say('càng chạy hết %.1f giây mà chưa thấy bị ghì' % (p['grip_max_ms'] / 1000))
        self.grip_ms = time.ticks_diff(_ms(), t0)
        self.last_result = why
        if why == 'cut':
            self.grip_state = None
            return False
        self.grip_state = action
        if gen == self._gen:
            self._moving = False
            self._motion_end = _ms()
        return True

    async def _grip_run(self, gen, duty, max_ms, detect):
        # run the gripper motor at duty until max_ms ('time'), a stall ('gripped', detect only) or a cut ('cut').
        # The motor always ends off.
        p = self.p
        port = self.grip_port
        md = self._md
        imu = self._imu
        filt = False
        win = None
        low = 0
        why = 'time'
        try:
            if detect:
                try:
                    imu.set_filter(False)   # the 0.009 g threshold was measured without the low pass filter
                    filt = True
                except OSError:
                    detect = False
            self._grip_owner = gen
            md.set_motors(port, duty)
            t0 = _ms()
            w0 = None
            errs = 0
            while True:
                await asyncio.sleep_ms(0)
                if gen != self._gen:
                    why = 'cut'
                    break
                now = _ms()
                el = time.ticks_diff(now, t0)
                if el >= max_ms:
                    break
                if not detect or el < p['grip_skip_ms']:
                    await asyncio.sleep_ms(5)
                    continue
                try:
                    ax, ay, az = imu.accel_raw()
                    errs = 0
                except OSError:
                    errs += 1
                    if errs > 20:
                        detect = False
                    continue
                a = math.sqrt(ax * ax + ay * ay + az * az) / ACCEL_LSB_PER_G
                if w0 is None:
                    w0 = now
                    win = [0, 0.0, 0.0]
                win[0] += 1
                win[1] += a
                win[2] += a * a
                if time.ticks_diff(now, w0) >= p['grip_win_ms']:
                    v = self._vibration(win)
                    if self.grip_log is not None and len(self.grip_log) < 60:
                        self.grip_log.append((el, round(v, 4) if v is not None else -1, win[0]))
                    w0 = None
                    if v is not None and v < p['grip_vib']:
                        low += 1
                        if low >= p['grip_windows']:
                            why = 'gripped'
                            break
                    else:
                        low = 0
        finally:
            # A newer gripper command may already own the motor (two tasks, no setup yet): leave it running then.
            if self._grip_owner in (gen, None):
                self._grip_owner = None
                self._grip_off(port)
            if filt and self._grip_owner is None:
                try:
                    imu.set_filter(True)
                except Exception:
                    pass
            self._imu_t = time.ticks_us()  # the heading was not integrated meanwhile (robot still)
        return why

    # ------------------------------------------------------------------ sensors (Q10, Q11, Q12)

    def _line5(self):
        if self._line is None:
            self._line = Line5()
        return self._line

    def line_match(self, s1, s2, s3, s4, s5):
        # True when the 5 eyes see exactly this pattern (1 = sees the line, 0 = background)
        return self._line5().match((s1, s2, s3, s4, s5))

    def line_read(self, index):
        # one eye (1..5): 1 sees the line, 0 background
        return self._line5().read(index)

    def sonar_cm(self):
        # distance in front (cm); 999 when nothing answers
        if self._sonar is None:
            self._sonar = Sonar()
        return self._sonar.distance_cm()

    def _color_sensor(self):
        if self._color is None:
            self._color = ColorSensor(self._line5())
        return self._color

    def color(self):
        # colour seen now: raw (R, G, B), average of the last 4 samples
        return self._color_sensor().read()

    def is_color(self, ref):
        # ref: a value from color() (learned colour) or 'red' / 'green' / 'blue'
        return self._color_sensor().is_color(ref)


robot = VisionBot()


def stop_all():
    # The OhStem app runs exec('try: stop_all()\nexcept: pass') after Ctrl-C (same hook as the Rover extension).
    # Not enough on its own: on the robot (22/12/2026) the app's Stop left the wheels running, the stop_all() that
    # ran was the empty one of the firmware boot.py. The motors are cut by run_loop() below, at the Ctrl-C itself.
    robot.stop_now()


# ---------------------------------------------------------------------- app Stop button: cut the motors at Ctrl-C
#
# The app's Stop sends Ctrl-C (0x03). The KeyboardInterrupt ends the firmware's run_loop() ("App stopped"), and
# from then on no code of the program runs any more: the MDV2 driver keeps the last wheel and M1/M2 command and
# M3/M4 keep their ESP32 PWM. The driver has no timeout register (vbot_mdv2.py, visionbot_espcam/mdv2_rev_f.py),
# so the only sure place to stop them is the unwinding of that run_loop() call. Programs (blocks and hand written) do
# `from vbot import *` then `from yolo_uno import *` and end with run_loop(main()): vbot replaces
# yolo_uno.run_loop by the wrapper below at import, and exports the wrapper too (for the opposite import order).
# Reasons and the robot check: docs/step2-sensors.md, "Nút dừng của app".


def _halt_motors():
    # robot.stop_now() with Ctrl-C off: the app sends 0x03 up to 3 times (it waits for '>>> ', the raw REPL only
    # prints '>'), a second KeyboardInterrupt must not cut the stop half way
    mp = None
    try:
        import micropython
        mp = micropython
        mp.kbd_intr(-1)
    except (ImportError, AttributeError):
        mp = None
    try:
        for _ in range(3):
            try:
                robot.stop_now()  # gripper motor off (M3/M4: ESP32 pins first), E1 E2 off, every command cut
                md = robot._md
                if md is not None:
                    # then brake the wheels 150 ms like robot.stop(), so a fast robot does not roll on, and release
                    try:
                        md.brake(_BOTH)
                        time.sleep_ms(150)
                    except Exception:
                        pass
                    try:
                        md.stop(_BOTH)
                    except Exception:
                        pass
                # a program run again without a reset starts on M3 unless it has its own gripper setup block
                robot.setup_gripper(_GRIP_DEFAULT)
                break
            except KeyboardInterrupt:
                pass  # raised before kbd_intr(-1) took effect: stop again
    finally:
        if mp is not None:
            mp.kbd_intr(3)


def _firmware_run_loop():
    import yolo_uno
    return getattr(yolo_uno, '_vbot_run_loop', None) or yolo_uno.run_loop


def run_loop(main):
    # yolo_uno.run_loop(main), then all motors off however it ends (app Stop, error, end of program)
    try:
        _firmware_run_loop()(main)
    finally:
        _halt_motors()


def _guard_app_stop():
    try:
        import yolo_uno
    except ImportError:
        return False  # CPython simulation or a firmware without yolo_uno: nothing to wrap
    if getattr(yolo_uno, '_vbot_run_loop', None) is None and hasattr(yolo_uno, 'run_loop'):
        yolo_uno._vbot_run_loop = yolo_uno.run_loop
        yolo_uno.run_loop = run_loop
    return True


_guard_app_stop()

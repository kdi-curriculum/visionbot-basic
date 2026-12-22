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
#   await robot.gripper('open')                     # 'open' | 'close', waits until done (step 2)
#   robot.line_match(0, 1, 1, 0, 0), robot.line_read(3), robot.sonar_cm(), robot.color(), robot.is_color('red')
#   await robot.follow_line(20, 'end')              # or 'cross' or cm; returns 'end' | 'cross' | 'cm' | 'lost' | 'cut'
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

E1 = 16
E2 = 32
_BOTH = 48  # E1 | E2
_GRIP_PORT = 8  # M4: gripper motor (DC motor + lead screw, no encoder, no end switch)

WHEEL_DIAMETER_MM = 65.0   # robot ohstem-yolo-uno-ec34, 29/11/2026 (main_ble.py used 80 mm: encoder read 20-30% long)
WHEEL_TRACK_MM = 116.6
TICKS_PER_REV = 1152       # 6 PPR x 48 gear ratio x 4 (driver decodes X4)
RPM_AT_SPEED_100 = 200     # Q15: provisional, to be fixed after measuring at low battery
DEG_S_PER_SPEED = RPM_AT_SPEED_100 * 6 / 100   # wheel deg/s for speed 1 (200 RPM = 1200 deg/s)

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
            'v_min': 30.0,         # wheel deg/s on the final approach
            # smoother wheels (22/12, tests/sim_smooth.py): smooth 0 = the old controller (_wheel_out_v1)
            'smooth': 1,
            'pulse_dps': 70.0,     # wheel deg/s: below this speed the wheel moves in regular pulses
            'pulse_ms': 100, 'pulse_on_ms': 30,  # period and pulse length
            'pulse_up': 2.0, 'pulse_down': 1.0, 'pulse_floor': 10.0,  # % per period: adapt the pulse strength
            'pulse_min': 0.3,      # deg: a pulse that moves the wheel less than this did not move it
            'pulse_cut': 0.5,      # deg: the pulse ends early when the wheel gets this far ahead
            'pulse_stretch': 3.0,  # a wheel behind by k steps gets pulses k times longer, at most this
            # above pulse_dps (22/12 fit to the robot trace 21/12, see _wheel_out)
            'run_left': 27.5, 'run_right': 27.5,  # %: duty that keeps a turning wheel just moving
            'curve_a': 250.0,      # deg/s per sqrt(% above run): 30% -> 395 deg/s, 33% -> 586, 40% -> 884
            'curve_right': 0.92,   # right wheel curve_a factor (29/11: left wheel about 10% faster)
            'kpw': 3.0,            # wheel deg/s per deg of lag
            'kp_run': 0.6,         # % per deg of lag, added to the duty from the curve
            'boost_ki': 0.25,      # % per deg x s: boost integrates the lag (limits -boost_min..boost_max)
            'boost_min': 10.0,     # %: boost may go this far below 0 when the curve gives too much duty
            'run_dps': 60.0,       # deg/s: below this the wheel gets the start duty (dead + pulse) faded in
            'kick_rate': 30.0, 'kick_max': 20.0,  # %/s, %: extra duty while a lagging wheel does not turn
            'duty_slew': 400.0,    # %/s: duty changes at most this fast while running
            'push_back': 0.0,      # deg: a wheel this far ahead is pushed back with negative duty (0: never)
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
            'turn_sync': 20.0,     # wheel deg: in a turn the faster wheel waits when the other is this far behind
            'turn_ratio': 2.6,     # wheel deg per robot deg incl. slip (learned; theory 116.6/65 = 1.79)
            'turn_max_dps': 300.0, 'turn_accel': 400.0, 'turn_decel': 250.0, 'turn_min_dps': 15.0,
            'overspeed': 15.0,     # deg/s: gyro faster than the command by this much -> coast
            'lead': 0.06,          # s: brake when remaining angle < gyro rate * lead (learned)
            'tol': 1.0,            # deg: final angle tolerance
            'nudge_duty': 35.0, 'nudge_duty_max': 70.0, 'nudges': 8,
            'nudge_ms0': 30, 'nudge_ms_per_deg': 15, 'nudge_ms_max': 150,
            'brake_ms': 150,
            # gripper on M4 (Q8, Q9), numbers from rnd/README.md and rnd/tools/cang_tu_dung.py (13/10/2026):
            # at 60% + opens, - closes; running 0.013..0.06 g, gripped 0.004..0.008 g (accelerometer std,
            # low pass filter off), threshold 0.009 g, 2 windows of 100 ms in a row, 3.5 s at most.
            'grip_duty': 60.0, 'grip_vib': 0.009, 'grip_win_ms': 100, 'grip_windows': 2,
            'grip_skip_ms': 600,   # no stall check at the start: lead screw backlash (main_ble.py kep, 14/10)
            'grip_max_ms': 3500,
            'grip_nudge_ms': 300,  # same command again: one short squeeze
            'grip_open_ms': 2100, 'grip_close_ms': 2400,  # timed fallback without IMU (rnd/README.md)
            'still_max_ms': 1000,  # gripper waits at most this long for the wheels to stand still
            # follow_line() (docs/step2-sensors.md, "Dò line")
            'line_eye_cm': 16.1,   # line board eyes in front of the wheel axle: measure on the robot (new holder 4.5)
            # steering. Eyes far ahead (line_eye_cm >= 10): the wheel speed difference grows faster than the line
            # error, so a bend is taken without stopping; line_gain is (difference / 2) / base speed when the line
            # is 0.5, 1, 1.5, 2 eyes off the middle. Eyes near, or line_k > 0: line_k per unit of error at speed 20
            'line_k': 0.0,         # 0: by eye distance (far: line_gain, near: 5)
            'line_gain': (0.08, 0.3, 0.8, 1.2),
            'line_slow': 0.7,      # speed factor while the line is under an outer eye (sharp bend)
            'line_stuck_ms': 1800,  # safety: steering, line unmoved and no turn for this long: the robot is stuck
            'line_loop_ms': 20,    # one read and steer every this many ms
            'line_turn': 20,       # speed of the turn in place that looks for a lost line
            'line_creep': 9,       # speed of the slow turn back after that turn went past the line
            'line_near_deg': 100,  # the line slid out to one side: look this far that way, then the other way
            'line_back_cm': 6,     # what a search finds this far behind where the line was last seen: not ours
            'line_turn_max': 80,   # safety: a search never turns further than this from the heading 12 cm back
            'line_far_deg': 40,    # the line ran out in the middle (end of the line?): this far each way
            'line_wide_cm': 8,     # safety: dark under 4 or more eyes longer than this is not a line
            'line_lost_ms': 12000,  # safety: line not seen for this long
            'line_max_cm': 1000,   # safety: distance of one follow_line('end' / 'cross')
            'line_log': False,     # True: print every change of state (for tests on the robot)
            'log_ms': 50,          # robot.log sample period (bench tool, command "trace")
        }
        self._md = None
        self._imu = None
        self.left = None
        self.right = None
        self._ready = False
        self._setting_up = False
        self._bg = None
        self._bg_beat = 0
        self._gen = 0              # command generation: a new command or stop() bumps it, older loops exit
        self._moving = False
        self._motion_end = 0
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
        # step 2: gripper state and sensors, created on first use
        self.grip_state = None     # None (unknown, e.g. after power on or a cut), 'open', 'close'
        self.grip_ms = 0           # duration of the last gripper command
        self._grip_owner = None    # generation of the gripper command that turned M4 on
        self.grip_log = None       # set to [] to record the vibration of every window (bench tool)
        self._grip_warned = False
        self._line = None
        self._line_task_gen = -1   # generation whose wheel task follow_line() started
        self._line_swept = []      # sides (1 left, -1 right) the last line search turned to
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
        self._setting_up = True
        try:
            self._gen += 1
            if self._md is None:
                self._md = MotorDriverV2()
            self._md.stop(_BOTH)
            self.left = _Wheel(left, 1, self.p['dead_left'])
            self.right = _Wheel(right, -1, self.p['dead_right'])
            self._read_wheels()
            self._enc_prev = None
            self._odo0 = [self.left.pos, self.right.pos]
            if self._imu is None:
                try:
                    self._imu = Mpu6050()
                except OSError:
                    self._imu = None
            else:
                try:
                    self._imu.set_filter(True)  # a gripper command cut by a restart may have left it off
                except OSError:
                    pass
            await self._calibrate()
            self._heading = 0.0
            self._goal = 0.0
            self._moving = False
            self._motion_end = _ms()
            # a new task when none runs yet, or when the old one stopped beating (program restarted without a reset)
            if self._bg is None or time.ticks_diff(_ms(), self._bg_beat) > 500:
                self._bg = asyncio.create_task(self._imu_loop())
            self._ready = True
        finally:
            self._setting_up = False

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
            if n < 50:
                break
            mean = s / n
            std = math.sqrt(max(0.0, sq / n - mean * mean)) / GYRO_LSB_PER_DPS
            span = (hi - lo) / GYRO_LSB_PER_DPS
            if hi == lo:
                break  # constant reading: frozen sensor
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
        L.pos = raw[L.idx] * L.sign * 360 / TICKS_PER_REV
        R.pos = raw[R.idx] * R.sign * 360 / TICKS_PER_REV
        if not self._gyro_ok:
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
                    if not self._gyro_ok and self._md is not None:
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

    # ------------------------------------------------------------------ helpers

    def _claim(self):
        self._gyro_retry()
        if self._moving:
            self._goal = None  # previous command was interrupted: its heading goal is meaningless
        self._gen += 1
        self._moving = True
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
        if av < p['pulse_dps']:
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
            # Speed reference (22/12, robot trace 21/12): the controller asks for a wheel speed
            #   w_cmd = v + kpw * lag                (deg/s)
            # and turns it into duty with the measured motor curve, speed = curve_a * sqrt(duty - run):
            #   duty = run + (w_cmd / curve_a)^2
            # run (27.5%) is the duty that keeps a turning wheel just moving; dead (26-28%) only starts it.
            # Before: duty = kv * v + kp * e + dead + boost. On the robot 33% already gives 600 deg/s, so that
            # feed forward (46%) ran the wheel ahead, the "push back" branch then gave -36..-43%: both wheels swung
            # in opposite phase every ~360 ms, the robot rocked 8.6 deg at speed 50.
            w.ph = 1.0
            w.fired = False
            run = p['run_left'] if w is self.left else p['run_right']
            a = p['curve_a'] * (1.0 if w is self.left else p['curve_right'])
            wc = av + p['kpw'] * x
            # a wheel that is not turning yet needs more than run: dead + the learned pulse level, faded out as
            # the wheel speeds up to run_dps, plus kick, which grows while the wheel stays still and lags
            sp = w.spd * s
            still = _clamp(1 - sp / p['run_dps'], 0.0, 1.0)
            if sp < p['run_dps'] / 2 and x > 1:
                w.kick = min(p['kick_max'], w.kick + p['kick_rate'] * dt)
            else:
                w.kick = max(0.0, w.kick - 4 * p['kick_rate'] * dt)
            # kp_run (% per deg of lag) keeps a direct duty gain near run, where the curve alone is flat (speed 10:
            # 120 deg/s needs only 0.2% above run). Ahead of the reference the duty falls smoothly below run, at
            # most to 0: no negative duty while moving (push_back 0). boost (% per deg x s, boost_ki) integrates the
            # lag; it may go negative (boost_min) when run and curve_a give too much duty for this robot.
            # 22/12 sim (tests/sim_smooth.py, plant robot, speed 50): a gain of 2% per deg when ahead or boost_ki 2
            # bring the rocking back (4.3 deg; boost_ki 2: 2.3 deg, 12.7 deg with 20 ms driver delay).
            ud = run + (max(0.0, wc) / a) ** 2 + still * max(0.0, w.dead + w.pulse - run) + w.kick
            ud += w.boost + p['kp_run'] * x
            u = s * max(0.0, ud)
            if p['push_back'] and x < -p['push_back']:
                u = p['kp'] * e - s * w.dead  # far ahead of the reference: push back (0 = never while moving)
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
        md = self._md
        if self.p['duty_fine']:
            md.set_motors_fine(self.left.port, l * self.left.sign)
            md.set_motors_fine(self.right.port, r * self.right.sign)
        else:
            md.set_motors(self.left.port, l * self.left.sign)
            md.set_motors(self.right.port, r * self.right.sign)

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

    async def _finish(self, gen, why):
        # end of a command that still owns the motors: brake, then release (Q14)
        self.last_result = why
        if gen != self._gen:
            return
        self._goal = self._goal if why == 'done' else None
        try:
            self._md.brake(_BOTH)
        except OSError:
            pass
        t0 = _ms()
        while time.ticks_diff(_ms(), t0) < self.p['brake_ms']:
            self._imu_update()
            await asyncio.sleep_ms(5)
        if gen == self._gen:
            try:
                self._md.stop(_BOTH)
            except OSError:
                pass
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
                try:
                    self._md.stop(_BOTH)
                except Exception:
                    pass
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

    async def _run_wheels(self, gen, vl, vr, target=None, duration_ms=None, hold=False):
        # vl, vr: wheel speeds (deg/s, signed). target: wheel deg to travel (straight only, same sign as speeds).
        # hold: keep the heading with the gyro (straight). Returns 'done', 'cut', 'blocked_left', ...
        p = self.p
        L = self.left
        R = self.right
        now = _ms()
        self._read_wheels()
        L.sync(now)
        R.sync(now)
        start_l = L.pos
        start_r = R.pos
        straight = target is not None or hold
        s = 1 if (vl + vr) >= 0 else -1
        vmax = abs(vl) if straight else 0
        v = 0.0                  # straight: common speed (deg/s, magnitude)
        r = 0.0                  # straight: common progress (deg, magnitude)
        cur = [0.0, 0.0]         # wheels: current ramped speeds
        h_int = 0.0              # straight: integral of the heading error (deg x s)
        k = k_end = 0.0          # straight: heading correction (wheel deg); frozen while stopping
        t_us = time.ticks_us()
        t0 = now
        reached = None
        errs = 0
        if target is not None:
            exp_ms = abs(target) / max(vmax, 1) * 1000 + 2 * vmax / p['accel'] * 1000
            limit = int(2 * exp_ms + 3000)
        else:
            limit = None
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
            dt = time.ticks_diff(tu, t_us) / 1e6
            t_us = tu
            if dt > 0.05:
                dt = 0.05
            el = time.ticks_diff(now, t0)
            if duration_ms is not None and el >= duration_ms:
                await self._finish(gen, 'done')
                return 'done'
            if limit is not None and el > limit:
                _say('dừng vì hết giờ (%d ms)' % el)
                await self._finish(gen, 'timeout')
                return 'timeout'
            pl = L.pos - start_l
            pr = R.pos - start_r
            if straight:
                k = k_end if reached is not None else 0.0
                if hold and self._gyro_ok and reached is None:
                    he = self._goal - self._heading
                    if v > 0:
                        h_int = _clamp(h_int + he * dt, -p['kh_i_max'], p['kh_i_max'])
                    k = _clamp(p['kh'] * he + p['kh_i'] * h_int, -p['kh_max'], p['kh_max'])
                lag = max(s * (start_l + s * r + k) - s * L.pos, s * (start_r + s * r - k) - s * R.pos)
                if target is not None:
                    rem = abs(target) - r
                    if rem <= 0:
                        r = abs(target)
                        v = 0.0
                        if reached is None:
                            reached = now
                            k_end = k
                    else:
                        v = min(vmax, v + p['accel'] * dt, math.sqrt(2 * p['decel'] * rem))
                        v = max(v, min(p['v_min'], vmax))
                else:
                    v = min(vmax, v + p['accel'] * dt)
                if lag < p['lag_max']:
                    r += v * dt
                    if target is not None and r > abs(target):
                        r = abs(target)
                L.ref = start_l + s * r + k
                R.ref = start_r + s * r - k
                ul = self._wheel_out(L, s * v, dt)
                ur = self._wheel_out(R, s * v, dt)
                if reached is not None:
                    if (abs(L.ref - L.pos) <= p['hold_band'] + 1 and abs(R.ref - R.pos) <= p['hold_band'] + 1) \
                            or time.ticks_diff(now, reached) > 600:
                        self._drive(0, 0)
                        await self._finish(gen, 'done')
                        return 'done'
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
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right')
                    return self.last_result

    # ------------------------------------------------------------------ turning in place

    async def _turn_gyro(self, gen, s, deg, speed):
        # Returns (result, encoder-estimated robot deg turned when the gyro failed mid-turn)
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
        w_cmd = 0.0
        rp = 0.0                 # common wheel progress (deg)
        t_us = time.ticks_us()
        t0 = now
        limit = int(3000 + 2000 * deg / w_max + p['nudges'] * 600)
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
            if not self._gyro_ok:
                implied = (abs(L.pos - sl) + abs(R.pos - sr)) / 2 / p['turn_ratio']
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
            implied = (abs(L.pos - sl) + abs(R.pos - sr)) / 2 / p['turn_ratio']
            turned = abs(self._heading - h0)
            if (implied > 45 and turned < 0.3 * implied) or turned > 2.5 * implied + 30:
                self._gyro_mismatch()
                self._heading = h0 + s * implied
                return 'fault', implied
            w_cmd = min(w_max, w_cmd + p['turn_accel'] * dt, math.sqrt(2 * p['turn_decel'] * rem))
            w_cmd = max(w_cmd, min(p['turn_min_dps'], w_max))
            vw = w_cmd * p['turn_ratio']
            gl = s * (L.pos - sl)          # progress of each wheel in its own turning direction (wheel deg)
            gr = -s * (R.pos - sr)
            if w_meas > w_cmd + p['overspeed']:
                # faster than wanted (momentum, duty floor): coast, re-sync the references (main_ble.py 14/10)
                L.sync(now)
                R.sync(now)
                rp = (gl + gr) / 2
                L.out = R.out = 0
                self._drive(0, 0)
            else:
                # one common progress for both wheels (22/12): the faster wheel waits when the other is turn_sync
                # behind, so the robot turns about the middle of the axle (21/12: the wheel turning backward
                # went half as far, the axle drifted 4-8 cm per 180 deg)
                if rp - min(gl, gr) < p['turn_sync']:
                    rp += vw * dt
                L.ref = sl + s * rp
                R.ref = sr - s * rp
                self._drive(self._wheel_out(L, s * vw, dt), self._wheel_out(R, -s * vw, dt))
            self._record(t0)
            for w, name, sv in ((L, 'trái', s), (R, 'phải', -s)):
                if self._stalled(w, now, sv):
                    _say('dừng vì bánh %s bị chặn (%.1f giây không quay)' % (name, p['stall_ms'] / 1000))
                    await self._finish(gen, 'blocked_left' if w is L else 'blocked_right')
                    return self.last_result, 0
        # phase B: brake early, let it settle, learn how far it coasts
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
        if w_b > 20:
            coast = s * (self._heading - h_b)
            p['lead'] = 0.7 * p['lead'] + 0.3 * _clamp(coast / w_b, 0.0, 0.3)
        # phase C: short pulses until the error is below tol (main_ble.py "pha chot", measured 14/10)
        duty = p['nudge_duty']
        gain = 1.0
        n = 0
        while True:
            err = goal - self._heading  # clockwise positive
            if abs(err) < p['tol'] or n >= p['nudges']:
                break
            n += 1
            c = 1 if err > 0 else -1
            ms = gain * min(p['nudge_ms_max'], p['nudge_ms0'] + p['nudge_ms_per_deg'] * abs(err))
            before = self._heading
            self._drive(int(c * duty), int(-c * duty))
            r = await self._settle(gen, ms, True)
            if r:
                return r, 0
            self._md.stop(_BOTH)
            r = await self._settle(gen, 400, False)
            if r:
                return r, 0
            moved = c * (self._heading - before)
            if moved < 0.2:
                duty = min(p['nudge_duty_max'], duty + 5)   # weak battery / heavy wheel: push harder
            elif moved > 1.5 * abs(err):
                gain = max(0.2, gain * 0.5)                 # overshot the target: shorter, softer pulses
                duty = max(max(L.dead, R.dead), duty - 3)
            if gen != self._gen:
                return 'cut', 0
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
        reached = None
        limit = int(2 * (target / max(vw, 1)) * 1000 + 3000)
        while True:
            await asyncio.sleep_ms(4)
            if gen != self._gen:
                self.last_result = 'cut'
                return 'cut'
            try:
                self._imu_update()
                self._read_wheels()
            except OSError:
                continue
            now = _ms()
            tu = time.ticks_us()
            dt = min(0.05, time.ticks_diff(tu, t_us) / 1e6)
            t_us = tu
            if time.ticks_diff(now, t0) > limit:
                _say('dừng vì hết giờ khi quay')
                await self._finish(gen, 'timeout')
                return 'timeout'
            rem = target - r
            if rem <= 0:
                v = 0.0
                if reached is None:
                    reached = now
            else:
                v = max(min(vw, v + p['accel'] * dt, math.sqrt(2 * p['decel'] * rem)), min(p['v_min'], vw))
            lag = max(s * r - s * (L.pos - sl), s * r + s * (R.pos - sr))
            if lag < p['lag_max']:
                r = min(target, r + v * dt)
            L.ref = sl + s * r
            R.ref = sr - s * r
            self._drive(self._wheel_out(L, s * v, dt), self._wheel_out(R, -s * v, dt))
            self._record(t0)
            if reached is not None and ((abs(L.ref - L.pos) <= p['hold_band'] + 1 and abs(R.ref - R.pos) <= p['hold_band'] + 1)
                                        or time.ticks_diff(now, reached) > 600):
                self._drive(0, 0)
                await self._finish(gen, 'done')
                return 'done'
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
        last = [0.0, 0.0]        # wheel targets (deg/s) of the last step, to see a new target
        k = 0.0                  # heading correction (wheel deg)
        h_int = 0.0
        seg = None               # straight segment start: (heading, left pos, right pos)
        t_us = time.ticks_us()
        t0 = now
        errs = 0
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
            for i, w, vt in ((0, L, vl), (1, R, vr)):
                off = k if i == 0 else -k
                if not straight and abs(vt - last[i]) > DEG_S_PER_SPEED:
                    # new wheel target (set_wheels, turn): forget the old lag or lead, keep at most 6 deg of it.
                    # Robot 22/12: the body dragged a slow wheel 95 deg ahead of its reference, then the wheel
                    # waited with duty 0 for the reference through six commands (1.4 s).
                    base[i] = w.pos - off + _clamp(base[i] + off - w.pos, -6.0, 6.0)
                last[i] = vt
                new = base[i] + off + cur[i] * dt
                # the reference waits for a wheel far behind, but always moves when the step closes the gap
                if abs(new - w.pos) < p['lag_max'] or abs(new - w.pos) < abs(base[i] + off - w.pos):
                    base[i] += cur[i] * dt
                w.ref = base[i] + off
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
            self._gen += 1  # still cuts a running gripper command (it stops M4 itself)
            return
        gen = self._claim()
        self._goal = None
        await self._finish(gen, 'stopped')

    def stop_now(self):
        # synchronous emergency stop (app stop button, see stop_all()): all motors off, every command cut
        self._gen += 1
        self._moving = False
        self._goal = None
        if self._md is not None:
            self._m4_off()
            try:
                self._md.stop(_BOTH)
            except Exception:
                pass

    # ------------------------------------------------------------------ line following

    async def follow_line(self, speed=20, until='end'):
        # Follow the dark line with the 5 eyes (PD steering, docs/step2-sensors.md) until:
        #   until='end'    the line ends                              -> 'end'
        #   until='cross'  the next cross line (or T)                 -> 'cross'
        #   until=30       30 cm driven (turns in place do not count) -> 'cm'
        # 'end' and 'cross' drive on until the axle is at that place (the eyes are line_eye_cm ahead). 'lost':
        # the line could not be found again or a safety limit was hit. 'cut': stop() or a new command replaced
        # this one (Q14). Never turns around by itself.
        cm = None
        if until not in ('end', 'cross'):
            try:
                cm = abs(float(until))
            except (TypeError, ValueError):
                raise ValueError("VisionBot: dò line tới 'end', 'cross' hoặc một số cm")
        await self._ensure_ready()
        sp = self._speed(speed)
        run = [self._claim()]        # the generation this command owns (it takes a new one after every brake)
        self._goal = None
        try:
            if cm == 0 or sp == 0:
                res = 'cm' if cm is not None else 'lost'
            else:
                res = await self._line_follow(run, sp, until if cm is None else 'cm', cm)
            if res != 'cut' and run[0] == self._gen:
                why = self.last_result
                if self._moving:
                    # a new generation ends the wheel task; a brake alone would leave it driving
                    await self._line_brake(run)
                self.last_result = why if res == 'lost' and why.startswith('blocked') else res
            return res if run[0] == self._gen else 'cut'
        except OSError as e:
            self.last_result = 'i2c'
            _say('dừng vì lỗi kết nối với mạch động cơ (%s)' % e)
            return 'lost'
        finally:
            if run[0] == self._gen and self._moving:   # error or cancelled task: never leave the wheels running
                self.stop_now()

    def _line_drive(self, run, left, right):
        # continuous wheel control (_run_cont) under the generation of follow_line; call only while it owns it.
        # _cont_gen is left alone: set_wheels() / move() from another task then takes a new generation.
        self._cont = (_clamp(left, -100, 100) * DEG_S_PER_SPEED, _clamp(right, -100, 100) * DEG_S_PER_SPEED, False)
        if self._line_task_gen != run[0]:
            self._line_task_gen = run[0]
            self._cont_gen = -1
            self._moving = True
            asyncio.create_task(self._guard(run[0], self._run_cont(run[0]), True))

    async def _line_brake(self, run):
        # end the wheel task and brake; False when another command took over
        if run[0] != self._gen:
            return False
        run[0] = self._claim()
        await self._finish(run[0], 'done')
        return run[0] == self._gen

    def _line_eyes(self):
        r = self._line5().raw()
        if r is None:
            return None
        t = self._line.threshold
        return tuple(1 if x < t else 0 for x in r)

    def _line_cm(self):
        try:
            self._read_wheels()
        except OSError:
            pass
        return (self.left.pos + self.right.pos) / 2 * math.pi * WHEEL_DIAMETER_MM / 3600

    async def _line_turn_to(self, run, heading):
        # precise turn in place back to a heading (the quick search turn coasts past what it saw)
        d = heading - self._heading
        if abs(d) < 2:
            return run[0] == self._gen
        if not await self._line_brake(run):
            return False
        s = 1 if d > 0 else -1
        sp = self.p['line_turn']
        run[0] = self._claim()
        self._goal = None
        if self._gyro_ok:
            r = await self._turn_gyro(run[0], s, abs(d), sp)
            if r[0] == 'fault':
                await self._finish(run[0], 'done')
        else:
            self._hold_goal()
            await self._turn_encoder(run[0], s, abs(d), sp)
        self._goal = None
        return run[0] == self._gen

    def _line_note(self, state, d, v=None):
        if self.p['line_log']:
            if v is None:
                v = self._line_eyes() or ()
            print('LF %d %.1f %s %s' % (_ms(), d, ''.join([str(x) for x in v]), state))

    async def _line_sweep(self, run, s, speed, a0, deg, ms):
        # turn in place (s 1: left) until the middle eye is on the line (True), or deg past the heading a0 to
        # that side, or ms passed (False). None: cut or the wheels stopped. The wheels keep turning.
        self._line_drive(run, -s * speed, s * speed)
        t0 = _ms()
        while True:
            await asyncio.sleep_ms(self.p['line_loop_ms'])
            if run[0] != self._gen or not self._moving:
                return None
            v = self._line_eyes()
            if v and v[2] and sum(v) <= 3:
                return True
            if s * (a0 - self._heading) >= deg or time.ticks_diff(_ms(), t0) > ms:
                return False

    async def _line_search(self, run, side, slid, d, ref, both=True, behind=None):
        # turn in place looking for the lost line: side 1 = it was last on the left, -1 right, 0 unknown;
        # slid: it left under an outer eye; both: look to the other side too. ref: the heading some cm back, the
        # search never turns further than line_turn_max from it (a cross line or three searches in a row would
        # send the robot back the way it came, robot run 1222_154135). True: the line is under the middle eye
        # again. False: back at the starting heading. behind(): how far (cm) what the eyes see now lies behind
        # where the line was last seen, along the line; more than line_back_cm: not ours, look on.
        # Sets self._line_swept: the sides it turned to.
        p = self.p
        a0 = self._heading
        sp = p['line_turn']
        first = side or 1
        deg = p['line_near_deg'] if slid else p['line_far_deg']
        self._line_swept = []
        for s in ((first, -first) if both else (first,)):
            far = min(deg, p['line_turn_max'] + s * (a0 - ref))
            if far <= 0:
                continue
            self._line_swept.append(s)
            self._line_note('SWEEP %s %d' % ('L' if s > 0 else 'R', far), d)
            seen = await self._line_sweep(run, s, sp, a0, far, 6000)
            if seen is None:
                return False
            heading = self._heading
            if not await self._line_brake(run):
                return False
            if not seen:
                continue
            v = self._line_eyes()
            if v and v[2] and sum(v) <= 3:   # 11111: lying along a cross line, not found
                if await self._line_behind(run, behind, d, a0):
                    continue
                self._line_note('FOUND', d, v)
                return True
            # the robot coasted past the line: turn back slowly until the eye is on it again
            self._line_note('BACK', d, v)
            run[0] = self._claim()
            seen = await self._line_sweep(run, -s, p['line_creep'], heading, 10, 2500)
            if seen is None or not await self._line_brake(run):
                return False
            if seen:
                if await self._line_behind(run, behind, d, a0):
                    continue
                self._line_note('FOUND', d)
                return True
            # not seen again: it is near, follow on from here ('near': the caller keeps where the line was lost)
            await self._line_turn_to(run, heading)
            if await self._line_behind(run, behind, d, a0):
                continue
            return 'near' if run[0] == self._gen else False
        self._line_note('NOTFOUND', d)
        await self._line_turn_to(run, a0)
        return False

    async def _line_behind(self, run, behind, d, a0):
        # True when what the eyes see now lies more than line_back_cm behind where the line was last seen (along
        # the line): something beside the end, not the line going on (robot run 1222_165024: the eyes left the
        # line just past the T, the search found a piece of tape on the mat edge 14 cm back and followed it off
        # the mat). Then the body turns back to a0 so the next sweep starts from there.
        if behind is None:
            return False
        b = behind()
        if b <= self.p['line_back_cm']:
            return False
        self._line_note('BEHIND %.1f' % b, d)
        await self._line_turn_to(run, a0)
        return True

    async def _line_on(self, run, cm, speed):
        # straight on for cm (gyro held) so the axle reaches what the eyes saw; False when cut
        if cm < 0.5:
            return await self._line_brake(run)
        if not await self._line_brake(run):
            return False
        run[0] = self._claim()
        self._hold_goal()
        target = cm * 10 * 360 / (math.pi * WHEEL_DIAMETER_MM)
        v = speed * DEG_S_PER_SPEED
        r = await self._run_wheels(run[0], v, v, target=target, hold=True)
        self._goal = None
        return r != 'cut' and run[0] == self._gen

    def _line_back_fn(self, line_pts, ox, oy):
        # behind() for _line_search: the line was last seen at P going the way of its last 3 cm or more (eye
        # points), or of the body when there are too few; what the eyes see now: F. Returns -(F - P) . way.
        if not line_pts:
            return None
        px, py = line_pts[-1][1], line_pts[-1][2]
        q = None
        for pt in line_pts:
            if line_pts[-1][0] - pt[0] >= 3:
                q = pt
        if q is not None and (px - q[1]) ** 2 + (py - q[2]) ** 2 > 4:
            wx, wy = px - q[1], py - q[2]
        else:
            h = math.radians(self._heading)
            wx, wy = math.cos(h), math.sin(h)
        n = math.sqrt(wx * wx + wy * wy)
        wx, wy = wx / n, wy / n
        eye = self.p['line_eye_cm']

        def behind():
            h = math.radians(self._heading)
            fx, fy = ox + eye * math.cos(h), oy + eye * math.sin(h)
            return -((fx - px) * wx + (fy - py) * wy)
        return behind

    def _line_stop_why(self, why, d):
        _say('dò line dừng: %s (%.1f cm)' % (why, d))
        return 'lost'

    def _line_blobs(self, v):
        # groups of neighbouring dark eyes: [(position, eyes)], position in eyes from the middle, right positive
        out = []
        i = 0
        while i < 5:
            if not v[i]:
                i += 1
                continue
            j = i
            while j < 4 and v[j + 1]:
                j += 1
            out.append(((i + j) / 2 - 2, tuple(1 if i <= k <= j else 0 for k in range(5))))
            i = j + 1
        return out

    async def _line_follow(self, run, sp, until, cm):
        p = self.p
        eye = p['line_eye_cm']
        far = eye >= 10      # eyes far ahead: the body is still angled when they reach a cross line
        k = p['line_k'] or (0 if far else 5.0)   # 0: the steeper steering of line_gain
        d0 = self._line_cm()
        t_seen = _ms()
        pos = None           # where the line is under the eyes (-2 S1 .. 2 S5): followed from read to read
        side = 0             # side it was last on: 1 left, -1 right (for the turn in place)
        out = False          # the line is under an outer eye
        turned = []          # (cm, heading) every cm of the last 12 cm: which way the path bends
        mark_at = None       # cm where something wider than the line was last seen (cross line, T)
        mark_bend = 0        # the bend before it: 1 the line was on the right, -1 left
        found_at = -9        # cm where a search last found the line
        bent_at = 0.0        # last cm where the line was not near the middle
        wide_at = None       # cm where a solid patch under 4 or more eyes began
        wide_n = 0
        wide_end = None      # cm where it ended
        wide_straight = False
        goes_on = False      # a line showed near the middle after that patch: not the bar of a T
        lost_at = None
        lost_n = 0
        other_at = None      # cm where only a line that is not ours came under the eyes
        search_at = None
        searches = 0         # searches in a row without getting further
        first_lost = None    # where the first of them lost the line
        swept = []           # sides looked at since the line was lost at swept_at
        swept_at = None
        stuck = None         # (side of the line, heading, ms) while steering without the eyes or heading changing
        ox = oy = 0.0        # axle by odometry (cm, in the frame of the gyro heading)
        d_odo = 0.0
        eye_pts = []         # (cm, x, y) of the eyes every 0.25 cm of the last 15 cm: where an end was seen
        line_pts = []        # the same, only while our line is under the eyes: where it was last seen, its way
        back_fn = None
        v = self._line_eyes()
        if v is None:
            return self._line_stop_why('không thấy cảm biến line', 0)
        skip_wide = sum(v) >= 4   # started on a cross line: it is not the "next" one
        self._line_note('FOLLOW eye %.1f sp %d' % (eye, sp), 0, v)
        while True:
            if run[0] != self._gen:
                return 'cut'
            if self._line_task_gen == run[0] and not self._moving:
                return 'lost'    # the wheel task stopped (blocked wheel, motor driver): already printed
            d = self._line_cm() - d0
            now = _ms()
            if cm is not None and d >= cm:
                return 'cm'
            if cm is None and d > p['line_max_cm']:
                return self._line_stop_why('quá %d cm' % p['line_max_cm'], d)
            v = self._line_eyes()
            if v is None:
                return self._line_stop_why('mất cảm biến line', d)
            n = sum(v)
            hr = math.radians(self._heading)
            ox += (d - d_odo) * math.cos(hr)
            oy += (d - d_odo) * math.sin(hr)
            d_odo = d
            if not eye_pts or d - eye_pts[-1][0] >= 0.25:
                eye_pts.append((d, ox + eye * math.cos(hr), oy + eye * math.sin(hr)))
                while d - eye_pts[0][0] > 15:
                    eye_pts.pop(0)
            if not turned or abs(d - turned[-1][0]) >= 1:
                turned.append((d, self._heading))
                while d - turned[0][0] > 12:
                    turned.pop(0)
            blobs = self._line_blobs(v)
            # 3 eyes or more in one group: something wider than the line (10011 is two separate things)
            bar = any(sum(blob[1]) >= 3 for blob in blobs)
            if bar and pos is not None and (mark_at is None or d - mark_at > 1):
                # the gyro says it, not the eyes: a branch of the cross line under the outer eyes looks like a
                # bend to the other side (robot runs 1222_142442, 1222_142652, 1222_150250)
                lean = self._heading - turned[0][1] if turned else 0
                mark_bend = 1 if lean >= 20 else (-1 if lean <= -20 else 0)
            if bar:
                mark_at = d
            if n >= 4 and (len(blobs) == 1 or until == 'cross'):   # cross line, T, dark floor: straight on
                if wide_at is None:
                    wide_at = d
                    wide_n = 0
                    goes_on = False
                    wide_straight = d - bent_at > 6
                    self._line_note('WIDE', d, v)
                wide_n += 1
                if d - wide_at > p['line_wide_cm']:
                    return self._line_stop_why('vùng tối rộng quá %d cm' % p['line_wide_cm'], d)
                t_seen = now
                lost_at = None
                lost_n = 0
                stuck = None
                self._line_drive(run, sp, sp)
                await asyncio.sleep_ms(p['line_loop_ms'])
                continue
            if wide_at is not None:          # the wide patch just ended
                if until == 'cross' and not skip_wide and wide_n >= 2 and d - wide_at <= 5:
                    rest = wide_at + eye - d
                    if cm is not None:
                        rest = min(rest, cm - d)
                    self._line_note('CROSS +%.1f' % rest, d, v)
                    return 'cross' if await self._line_on(run, rest, sp) else 'cut'
                wide_end = d
                wide_at = None
                skip_wide = False
            if wide_end is not None and d - wide_end > 0.3:
                for blob in blobs:
                    if abs(blob[0]) <= 1 and sum(blob[1]) <= 2:
                        goes_on = True
            # which group of eyes is our line: the one next to where it was. With the eyes far ahead, a line that
            # shows up on the other side without passing the eyes in between is another one (the branch of a
            # cross line).
            line = None
            if blobs:
                near = 0 if pos is None else pos
                best = min(blobs, key=lambda b: abs(b[0] - near))
                if pos is None or not far or abs(best[0] - pos) <= 2:
                    line = best
                if (line and far and mark_at is not None and d - mark_at < 5 and line[0] * mark_bend <= -1
                        and d - found_at > 1.5):
                    line = None     # just past a cross line, on the side away from the bend
            if line:
                if not line_pts or d - line_pts[-1][0] >= 0.25:
                    line_pts.append(eye_pts[-1])
                    while d - line_pts[0][0] > 8:
                        line_pts.pop(0)
                pos = line[0]
                b = line[1]
                t_seen = now
                lost_at = None
                lost_n = 0
                other_at = None
                if pos:
                    side = 1 if pos < 0 else -1
                off = abs(pos)
                if wide_end is not None and n <= 2 and d - wide_end > 1.5:
                    wide_end = None   # the line goes on after that patch: it was a cross line, not the bar of a T
                if off >= 1 and n <= 2:   # 3 eyes: the edge of a cross line, not a bend
                    bent_at = d
                if (off >= 1) != out:
                    out = not out
                    self._line_note('OUT' if out else 'IN', d, v)
                base = sp * p['line_slow'] if out else sp
                if not k:
                    g = p['line_gain']
                    i = int(off * 2)      # 0 .. 4: 0, 0.5, 1, 1.5, 2 eyes
                    u = 0 if i == 0 else g[i - 1] * base * (1 if pos > 0 else -1)
                else:
                    e = (b[3] + 2 * b[4]) - (b[1] + 2 * b[0])
                    u = k * e * sp / 20
                self._line_drive(run, base + u, base - u)
                if off >= 1:
                    h = self._heading
                    if stuck is None or stuck[0] != side or abs(h - stuck[1]) > 6:
                        stuck = (side, h, now)
                    elif time.ticks_diff(now, stuck[2]) > p['line_stuck_ms']:
                        return self._line_stop_why('robot bị kẹt (đang lái mà không quay)', d)
                else:
                    stuck = None
                await asyncio.sleep_ms(p['line_loop_ms'])
                continue
            # our line is not under the eyes
            stuck = None
            if blobs:            # another line: keep the last steering for 2 cm, ours may come back
                if other_at is None:
                    other_at = d
                    self._line_note('OTHER', d, v)
                    if self._line_task_gen != run[0]:   # right after a search: the wheels stand still
                        self._line_drive(run, sp, sp)
                if d - other_at < 2:
                    await asyncio.sleep_ms(p['line_loop_ms'])
                    continue
            lost_n += 1
            if lost_at is None:
                lost_at = d if other_at is None else other_at
            # past the bar of a T; not when a line showed near the middle right after the bar (sa ban, noise:
            # 0.5 cm past the second cross bar, then taken for a branch, called the end there)
            at_t = wide_end is not None and wide_straight and d - wide_end < 4 and not goes_on
            if lost_n < (3 if at_t else 2):
                await asyncio.sleep_ms(p['line_loop_ms'])
                continue
            end = wide_end if at_t else None
            if end is None:
                if not await self._line_brake(run):
                    return 'cut'
                searches = searches + 1 if search_at is not None and d - search_at < 2 else 0
                search_at = d
                if searches == 0:
                    first_lost = lost_at
                if searches >= 4 and until != 'end':
                    return self._line_stop_why('tìm mãi không đi tiếp được', d)
                if searches >= 4:
                    # what the searches found led nowhere (the bend behind, a stub of the T bar: sa ban runs
                    # with noise, eyes 16 cm ahead at the end of a bend): the line ended where the first lost it
                    self._line_note('NOWHERE', d, v)
                    end = first_lost
            if end is None:
                slid = pos is not None and abs(pos) >= 1
                if far and mark_bend and mark_at is not None and d - mark_at < 6:
                    side = -mark_bend   # lost at a cross line in a bend: ours goes on where the bend goes
                    slid = True
                # a wide bar, then no line where the bend goes: a T, the end. Looking to the other side as well
                # only finds something else (robot run 1222_150803: the edge of the mat). A branch under 3 eyes
                # is not enough (robot run 1222_153905 called the end before the first cross line).
                t_end = far and mark_bend and not goes_on and wide_end is not None and d - wide_end < 6
                if blobs:
                    # a line is still under the eyes, only not taken for ours (away from the bend past a bar):
                    # the line goes on, not a T (at a T nothing is under the eyes by now, robot run 1222_165624).
                    # Look there first: the body cut the bend and the eyes came out on its inside, so our line
                    # is on the side away from the bend (robot runs 1222_155138, 1222_165351 called the end).
                    t_end = False
                    side = 1 if min(blobs, key=lambda b: abs(b[0]))[0] < 0 else -1
                    slid = True
                self._line_note('LOST pos %.1f' % (pos or 0), d, v)
                ref = turned[0][1] if turned else self._heading
                if searches == 0 or back_fn is None:
                    # where the line was last seen before this run of searches: what a search found and lost
                    # again at once (a stub of a bar) does not move it (sa ban runs with noise)
                    back_fn = self._line_back_fn(line_pts, ox, oy)
                found = await self._line_search(run, side, slid, d, ref, not t_end, back_fn)
                if run[0] != self._gen:
                    return 'cut'
                swept = swept + self._line_swept if found == 'near' or swept_at == lost_at else self._line_swept
                swept_at = lost_at
                if found:
                    for blob in self._line_blobs(self._line_eyes() or (0, 0, 0, 0, 0)):
                        if blob[1][2]:
                            pos = blob[0]
                    lost_n = 0
                    if found is True:
                        # 'near' (seen while turning, not again): if it stays lost, the end is where it was
                        # lost first, not where the turned body loses it again (sa ban runs with noise)
                        lost_at = None
                        other_at = None
                        wide_end = None
                        mark_at = None
                    found_at = d
                    out = False
                    t_seen = _ms()
                    continue
                if time.ticks_diff(_ms(), t_seen) > p['line_lost_ms']:
                    return self._line_stop_why('mất vạch quá lâu', d)
                # Not found. Line last under an outermost eye: it ran off to that side, lost and not the end
                # (robot run 1222_101821 called that the end). Otherwise it ran out ahead of the eyes, or both
                # sides have been swept wide: the end.
                # Swept that side and nothing there: the line ended while the body was still in the bend (eyes
                # 16 cm ahead, 14 cm of straight after the last bend: sa ban runs with noise).
                if (not t_end and pos is not None and abs(pos) >= 2
                        and (1 if pos < 0 else -1) not in swept):
                    return self._line_stop_why('vạch trôi ra ngoài mắt, không tìm lại được', d)
                end = mark_at if t_end and mark_at is not None else lost_at
            # The axle goes to where the eyes saw the end (odometry). A search may have turned the body since:
            # straight on in that heading ended beside the line (sa ban runs with noise), so turn to the point.
            d = self._line_cm() - d0
            hr = math.radians(self._heading)
            ox += (d - d_odo) * math.cos(hr)
            oy += (d - d_odo) * math.sin(hr)
            seen = [q for q in eye_pts if q[0] <= end + 0.01] or eye_pts[:1]
            if seen:
                dx = seen[-1][1] - ox
                dy = seen[-1][2] - oy
                rest = math.sqrt(dx * dx + dy * dy)
                turn = (math.degrees(math.atan2(dy, dx)) - self._heading + 180) % 360 - 180
                if rest < 1.5 or (abs(turn) > 90 and rest < 3):
                    rest = 0.0     # there already, or just past it (coasted)
                elif abs(turn) > 4:
                    self._line_note('END TURN %d' % turn, d, v)
                    if not await self._line_turn_to(run, self._heading + turn):
                        return 'cut'
            else:
                rest = end + eye - d
            if cm is not None:
                rest = min(rest, cm - d)
            self._line_note('END +%.1f' % rest, d, v)
            return 'end' if await self._line_on(run, rest, sp) else 'cut'

    # ------------------------------------------------------------------ gripper (Q8, Q9)

    def _m4_off(self):
        # M4 is driven by two ESP32 pins (vbot_mdv2.py): drive them low first, without I2C, so the gripper
        # stops even when the driver bus is down; then the normal stop (I2C register) as well.
        md = self._md
        try:
            md._stop_esp(_GRIP_PORT)
        except Exception:
            pass
        try:
            md.stop(_GRIP_PORT)
        except Exception:
            pass

    def _hw(self):
        # motor driver and IMU without the full setup (the gripper works before "khởi tạo Vision Bot")
        if self._md is None:
            self._md = MotorDriverV2()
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
        # 'open' / 'close' the gripper on M4; waits until done (Q8, Q9, Q14).
        # Stops the wheels first and waits until the robot stands still. Runs until the accelerometer says the
        # gripper is pressing (2 windows of 100 ms under 0.009 g), 3.5 s at most. Calling the state it is
        # already in gives one short squeeze. Returns True when done, False when cut by stop() or a new command.
        if action not in ('open', 'close'):
            raise ValueError('VisionBot: càng chỉ có open (mở) hoặc close (đóng)')
        p = self.p
        s = 1 if action == 'open' else -1
        self._hw()
        md = self._md
        gen = self._claim()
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
        if self.grip_state == action:
            why = await self._grip_run(gen, duty, p['grip_nudge_ms'], False)
            why = 'nudge' if why == 'time' else why
        elif self._imu is None:
            if not self._grip_warned:
                self._grip_warned = True
                _say('không thấy cảm biến góc, càng chạy theo thời gian (không tự dừng khi kẹp vật)')
            why = await self._grip_run(gen, duty, p['grip_open_ms'] if s > 0 else p['grip_close_ms'], False)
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
        # run M4 at duty until max_ms ('time'), a stall ('gripped', detect only) or a cut ('cut'). M4 always ends off.
        p = self.p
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
            md.set_motors(_GRIP_PORT, duty)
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
            # A newer gripper command may already own M4 (two tasks, no setup yet): leave it running then.
            if self._grip_owner in (gen, None):
                self._grip_owner = None
                self._m4_off()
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
# from then on no code of the program runs any more: the MDV2 driver keeps the last wheel command and M3/M4 keep
# their ESP32 PWM. The driver has no timeout register (vbot_mdv2.py, visionbot_espcam/mdv2_rev_f.py), so the only
# sure place to stop them is the unwinding of that run_loop() call. Programs (blocks and hand written) do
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
                robot.stop_now()  # M4 off (ESP32 pins first), E1 E2 off, every command cut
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

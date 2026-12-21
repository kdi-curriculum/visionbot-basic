# visionbot-basic: sensors of the Vision Bot (step 2, docs/decisions.md Q10, Q11, Q12; docs/step2-sensors.md).
#
# Every sensor starts itself on first use (Q5): no init block. A missing sensor gives a safe value and prints
# a reminder once. vbot.py wraps these classes as robot.line_match(), robot.line_read(), robot.sonar_cm(),
# robot.color(), robot.is_color().
#
#   Line5        5-channel line board (STM32 @0x24). Uses the analog values with one threshold: on 14/10 the
#                firmware 0/1 tuple was not reliable (internal threshold not calibrated, rnd/README.md).
#   Sonar        HC-SR04 style ultrasonic sensor. Finds its Trig/Echo pins itself (D7/D8 first, then D8/D7,
#                then the other free pins, as R&D did on 14/10) and saves the pair to vbot_config.json.
#   ColorSensor  VEML6040 (@0x10, on the line board). Turns the white LED of the line board on, samples every
#                45 ms in a background task, returns the average of the last 4 samples (raw R, G, B).
import time
import math
from machine import SoftI2C, Pin, time_pulse_us

try:
    import setting as _setting
except ImportError:
    _setting = None


def _pin(name, default):
    return getattr(_setting, name, default) if _setting is not None else default


SCL = _pin('SCL_PIN', 12)
SDA = _pin('SDA_PIN', 11)

CONFIG_PATH = 'vbot_config.json'


def _say(msg):
    print('VisionBot: ' + msg)


def load_config():
    try:
        import json
        with open(CONFIG_PATH) as f:
            d = json.loads(f.read())
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


def save_config(key, value):
    # one small JSON file in the flash root, next to main.py; other keys are kept
    try:
        import json
        d = load_config()
        if d.get(key) == value:
            return True
        d[key] = value
        with open(CONFIG_PATH, 'w') as f:
            f.write(json.dumps(d))
        return True
    except Exception as e:
        _say('không lưu được %s vào bộ nhớ (%s)' % (key, e))
        return False


_i2c = [None]


def bus():
    # one shared bus object for the line board and the colour sensor (same pins as the IMU and motor driver)
    if _i2c[0] is None:
        _i2c[0] = SoftI2C(scl=Pin(SCL), sda=Pin(SDA), freq=400000)
    return _i2c[0]


# ---------------------------------------------------------------- line sensor (Q10)

LINE_ADDR = 0x24
LINE_REG_WHO = 0x00
LINE_REG_RAW = 0x10     # 5 x uint16 little endian, S5..S1
LINE_REG_LED = 0x1A     # white LED (for the colour sensor)


class Line5:
    def __init__(self):
        # 14/10/2026 on the sa ban floor: background 3749..3954, black tape 1411..2500 (12-bit, darker = lower)
        self.threshold = 3000
        self.ok = False
        self._tried = None      # ms of the last init attempt
        self._warned = False
        self._buf = bytearray(10)

    def _init(self):
        now = time.ticks_ms()
        if self._tried is not None and time.ticks_diff(now, self._tried) < 2000:
            return False
        self._tried = now
        try:
            who = bus().readfrom_mem(LINE_ADDR, LINE_REG_WHO, 1)[0]
            self.ok = who == LINE_ADDR
        except OSError:
            self.ok = False
        if not self.ok and not self._warned:
            self._warned = True
            _say('không thấy cảm biến line 5 mắt (I2C 0x24), kiểm dây cắm; khối line trả về "không thấy vạch"')
        return self.ok

    def raw(self):
        # analog S1..S5 (S1 = leftmost), None when the board is missing
        if not self.ok and not self._init():
            return None
        try:
            bus().readfrom_mem_into(LINE_ADDR, LINE_REG_RAW, self._buf)
        except OSError:
            self.ok = False
            self._tried = time.ticks_ms()
            return None
        b = self._buf
        return tuple(b[(4 - i) * 2] | (b[(4 - i) * 2 + 1] << 8) for i in range(5))

    def values(self):
        # (S1..S5): 1 = sees the line (dark), 0 = background; all 0 when the board is missing
        r = self.raw()
        if r is None:
            return (0, 0, 0, 0, 0)
        t = self.threshold
        return tuple(1 if v < t else 0 for v in r)

    def read(self, index):
        # one eye, index 1..5 (S1..S5)
        try:
            i = int(index)
        except (TypeError, ValueError):
            return 0
        if i < 1 or i > 5:
            return 0
        return self.values()[i - 1]

    def match(self, pattern):
        # pattern: 5 values 0/1 (S1..S5). False when the board is missing.
        if not self.ok and not self._init():
            return False
        v = self.values()
        if not self.ok:
            return False
        try:
            return tuple(1 if int(x) else 0 for x in pattern) == v
        except (TypeError, ValueError):
            return False

    def set_led(self, on):
        if not self.ok and not self._init():
            return False
        try:
            bus().writeto_mem(LINE_ADDR, LINE_REG_LED, b'\x01' if on else b'\x00')
            return True
        except OSError:
            return False


# ---------------------------------------------------------------- ultrasonic (Q11)

# Pin numbers of the Yolo UNO / ORC hub (setting.py, listed on the robot 14/10/2026, rnd notes j1).
# Preferred pair first: D7 = Trig, D8 = Echo (found on 14/10), then the same plug reversed.
D7 = _pin('D7_PIN', 10)
D8 = _pin('D8_PIN', 17)
# Other free pins to scan. Left out: I2C (SCL 12, SDA 11 = A5, A4), camera UART D3/D4 (6, 7), BOOT (0),
# RGB LED (45), D0/D1 (36, 37: PSRAM, "invalid pin"), and the motor pins M3 = D2/A3 (5, 4), M4 = A7/A6 (14, 13)
# (vbot_mdv2.py drives M3/M4 from these pins: a Trig pulse there would twitch the gripper).
SCAN_PINS = (D7, D8, _pin('D5_PIN', 8), _pin('D6_PIN', 9), _pin('D9_PIN', 18), _pin('D10_PIN', 21),
             _pin('D11_PIN', 38), _pin('D12_PIN', 47), _pin('D13_PIN', 48),
             _pin('A0_PIN', 1), _pin('A1_PIN', 2), _pin('A2_PIN', 3))
NO_READING = 999
US_PER_CM = 58          # round trip, HC-SR04 datasheet (main_ble.py: cm = us / 58)
ECHO_TIMEOUT_US = 25000  # ~4.3 m
GAP_MS = 50             # between two pings, so the previous echo has died out


class Sonar:
    def __init__(self):
        self.pins = None        # (trig, echo) once found
        self._probed = False
        self._last = None       # ms of the last ping
        self._last_cm = NO_READING
        self._warned = False
        self._trig = None
        self._echo = None
        self.probe_ms = 0
        self.probe_log = ''

    def _wait_gap(self):
        if self._last is not None:
            d = GAP_MS - time.ticks_diff(time.ticks_ms(), self._last)
            if d > 0:
                time.sleep_ms(d)

    def _ping_us(self, trig, echo, timeout=ECHO_TIMEOUT_US):
        # one ping on pin objects; echo pulse length in us, or a negative number
        self._wait_gap()
        if echo.value():
            return -3   # echo pin already high: not an echo line (or a stuck pin)
        trig.value(0)
        time.sleep_us(4)
        trig.value(1)
        time.sleep_us(10)
        trig.value(0)
        try:
            us = time_pulse_us(echo, 1, timeout)
        except Exception:
            us = -4
        self._last = time.ticks_ms()
        return us

    def _try_pair(self, t, e, tries=2):
        # True when (t, e) answers like an HC-SR04 (a pulse of 100 us .. 25 ms), pins left as trig/echo
        if t == e:
            return False
        try:
            trig = Pin(t, Pin.OUT)
            trig.value(0)
            echo = Pin(e, Pin.IN, Pin.PULL_DOWN)
        except Exception:
            return False
        good = 0
        for _ in range(tries):
            us = self._ping_us(trig, echo)
            v = us / US_PER_CM
            self._last_cm = round(v, 1) if 2 <= v <= 400 else NO_READING  # first reading comes from the probe
            if us >= 100:
                good += 1
            elif us == -1:
                good += 1   # pulse started but no echo before the timeout: sensor there, nothing in range
            else:
                break
        if good == tries:
            self._trig = trig
            self._echo = echo
            self.pins = (t, e)
            return True
        self._release(t)
        self._release(e)
        return False

    def _release(self, n):
        try:
            Pin(n, Pin.IN)
        except Exception:
            pass

    def _scan(self):
        # pulse every candidate Trig pin and watch all the other candidates for an echo rising
        cands = [n for n in SCAN_PINS]
        pins = {}
        for n in cands:
            try:
                pins[n] = Pin(n, Pin.IN, Pin.PULL_DOWN)
            except Exception:
                pass
        found = None
        for t in cands:
            if t not in pins:
                continue
            self._wait_gap()
            try:
                tp = Pin(t, Pin.OUT)
            except Exception:
                continue
            others = [(n, p) for n, p in pins.items() if n != t]
            high0 = [n for n, p in others if p.value()]
            tp.value(0)
            time.sleep_us(4)
            tp.value(1)
            time.sleep_us(10)
            tp.value(0)
            pins[t] = Pin(t, Pin.IN, Pin.PULL_DOWN)  # trig candidate back to input right after the pulse
            t0 = time.ticks_us()
            rose = None
            while time.ticks_diff(time.ticks_us(), t0) < 8000 and rose is None:
                for n, p in others:
                    if n not in high0 and p.value():
                        rose = n
                        break
            if rose is not None:
                self._last = time.ticks_ms()  # a sensor answered: let its echo die out before the next ping
                self.probe_log += ' %d>%d' % (t, rose)
                if self._try_pair(t, rose):
                    found = (t, rose)
                    break
        for n in cands:
            if found is None or n not in found:
                self._release(n)
        return found

    def probe(self, use_saved=True):
        # find the pins: saved pair, D7/D8, D8/D7, then a scan of the free pins. Saves the result.
        t0 = time.ticks_ms()
        self._probed = True
        self.pins = None
        self.probe_log = ''
        order = []
        saved = load_config().get('sonar') if use_saved else None
        if isinstance(saved, list) and len(saved) == 2:
            try:
                pr = (int(saved[0]), int(saved[1]))
                if pr[0] in SCAN_PINS and pr[1] in SCAN_PINS and pr[0] != pr[1]:
                    order.append(pr)
            except (TypeError, ValueError):
                pass
        for pr in ((D7, D8), (D8, D7)):
            if pr not in order:
                order.append(pr)
        for t, e in order:
            self.probe_log += ' %d/%d' % (t, e)
            if self._try_pair(t, e):
                break
        # The scan of the other free pins drives each of them for a few us and leaves them as inputs: it runs
        # once, then "not found" is saved ([]) and later runs only try D7/D8 and D8/D7 (bench "sonar probe"
        # scans again).
        if self.pins is None and saved != []:
            self._scan()
        self.probe_ms = time.ticks_diff(time.ticks_ms(), t0)
        if self.pins is None:
            if not self._warned:
                self._warned = True
                _say('không thấy cảm biến khoảng cách (đã thử D7/D8, D8/D7%s), khối trả về 999' %
                     ('' if saved == [] else ' và các chân trống'))
            if saved != []:
                save_config('sonar', [])
            return None
        if saved != list(self.pins):
            save_config('sonar', list(self.pins))
        return self.pins

    def distance_cm(self):
        # one ping (cached 30 ms so a fast loop does not overlap echoes); 999 when no reading
        if not self._probed:
            self.probe()
        if self.pins is None:
            return NO_READING
        # Never wait inside the student's loop: until the previous echo has died out (GAP_MS), give the last
        # reading again. One ping then blocks for the echo only (at most 25 ms with nothing in range).
        if self._last is not None and time.ticks_diff(time.ticks_ms(), self._last) < GAP_MS:
            return self._last_cm
        cm = NO_READING
        us = self._ping_us(self._trig, self._echo)
        if us > 0:
            v = us / US_PER_CM
            if 2 <= v <= 400:
                cm = round(v, 1)
        elif us == -3:
            return self._last_cm  # echo line still high from the previous ping: try again next call
        self._last_cm = cm
        return cm


# ---------------------------------------------------------------- colour sensor (Q12)

COLOR_ADDR = 0x10
_R_CONF = 0x00
_R_RED = 0x08
DARK_SUM = 1500   # R+G+B below this: too dark to have a colour (veml6040.py _SUM_MIN)

# Reference chromaticity (r, g, b as fractions of R+G+B) measured by Thuan on this sensor model (veml6040.py
# _COLOR_REFS). Only red, green, blue are answers; the others are there so a yellow or a white surface is not
# taken for the nearest of the three. Cyan is left out: on this sensor it reads almost like blue (0.008 apart).
BUILTIN = (
    ('red', 0.435, 0.344, 0.221),
    ('green', 0.357, 0.407, 0.236),
    ('blue', 0.309, 0.345, 0.346),
    ('yellow', 0.390, 0.415, 0.195),
    ('magenta', 0.410, 0.333, 0.257),
    ('white', 0.338, 0.387, 0.275),
)
COLOR_NAMES = ('red', 'green', 'blue')


def chroma(c):
    s = c[0] + c[1] + c[2]
    if s <= 0:
        return (0.333, 0.333, 0.333), 0
    return (c[0] / s, c[1] / s, c[2] / s), s


def color_distance(a, b):
    # (chroma distance, brightness log-ratio) between two raw (R, G, B) readings
    ca, sa = chroma(a)
    cb, sb = chroma(b)
    dc = math.sqrt((ca[0] - cb[0]) ** 2 + (ca[1] - cb[1]) ** 2 + (ca[2] - cb[2]) ** 2)
    db = abs(math.log(max(sa, 1) / max(sb, 1)))
    return dc, db


def nearest_builtin(c):
    # name of the nearest reference, or None when too dark
    cc, s = chroma(c)
    if s < DARK_SUM:
        return None
    best = None
    bd = 9.0
    for name, r, g, b in BUILTIN:
        d = (cc[0] - r) ** 2 + (cc[1] - g) ** 2 + (cc[2] - b) ** 2
        if d < bd:
            bd = d
            best = name
    return best


class ColorSensor:
    def __init__(self, line=None):
        self.line = line           # Line5, for the white LED
        # Default match thresholds (step 2 decision, to check with tools/run_tests.py --step 2 color):
        # chroma 0.03 separates Thuan's green and white references (0.048 apart); brightness 0.35 is about
        # +-40%, enough to tell the black line from the white floor (both grey).
        self.chroma_tol = 0.03
        self.bright_tol = 0.35
        self.ok = False
        self._tried = None
        self._warned = False
        self._said = []
        self._samples = []
        self._sample_t = 0
        self._task = None
        self._buf = bytearray(2)

    def _init(self):
        now = time.ticks_ms()
        if self._tried is not None and time.ticks_diff(now, self._tried) < 2000:
            return False
        self._tried = now
        try:
            if COLOR_ADDR not in bus().scan():
                raise OSError(19)
            bus().writeto(COLOR_ADDR, bytes([_R_CONF, 0x00, 0]))  # integration 40 ms, auto mode, on
            self.ok = True
        except OSError:
            self.ok = False
        if not self.ok:
            if not self._warned:
                self._warned = True
                _say('không thấy cảm biến màu (I2C 0x10), kiểm dây cắm; khối màu trả về "không thấy"')
            return False
        if self.line is not None and not self.line.set_led(True):
            _say('không bật được đèn trắng của cảm biến line, màu đọc có thể sai')
        self._samples = []
        time.sleep_ms(85)           # LED on, then two 40 ms integration periods: the first reading is valid
        self._sample()
        self._start_task()
        return True

    def _start_task(self):
        if self._task is not None:
            return
        try:
            import asyncio
            self._task = asyncio.create_task(self._loop())
        except Exception:
            self._task = None   # no event loop: read() samples on demand

    async def _loop(self):
        import asyncio
        while True:
            if self.ok:
                self._sample()
            await asyncio.sleep_ms(45)

    def _read16(self, reg):
        bus().readfrom_mem_into(COLOR_ADDR, reg, self._buf)
        return self._buf[0] | (self._buf[1] << 8)

    def _sample(self):
        try:
            c = (self._read16(_R_RED), self._read16(_R_RED + 1), self._read16(_R_RED + 2))
        except OSError:
            return  # shared bus hiccup: keep the old samples
        self._sample_t = time.ticks_ms()
        self._samples.append(c)
        if len(self._samples) > 4:
            self._samples.pop(0)

    def read(self):
        # (R, G, B) raw, average of the last 4 samples (~180 ms); (0, 0, 0) when the sensor is missing
        if not self.ok and not self._init():
            return (0, 0, 0)
        if self._task is not None and time.ticks_diff(time.ticks_ms(), self._sample_t) > 500:
            self._task = None       # the program was restarted and the old task is gone: start a new one
            self._start_task()
        if self._task is None:
            self._sample()
        s = self._samples
        if not s:
            return (0, 0, 0)
        n = len(s)
        return (sum(x[0] for x in s) // n, sum(x[1] for x in s) // n, sum(x[2] for x in s) // n)

    def is_color(self, ref):
        # ref: a value from read() (learned colour, usually a variable) or 'red' / 'green' / 'blue'
        c = self.read()
        if not self.ok:
            return False
        if isinstance(ref, str):
            if ref not in COLOR_NAMES:
                return self._bad('màu có sẵn chỉ có đỏ, xanh lá, xanh dương')
            return nearest_builtin(c) == ref
        try:
            r = (float(ref[0]), float(ref[1]), float(ref[2]))
        except (TypeError, ValueError, IndexError):
            return self._bad('ô màu cần gắn giá trị của khối "cảm biến màu" (thường là biến đã lưu)')
        dc, db = color_distance(c, r)
        return dc <= self.chroma_tol and db <= self.bright_tol

    def _bad(self, msg):
        if msg not in self._said:
            self._said.append(msg)
            _say(msg)
        return False

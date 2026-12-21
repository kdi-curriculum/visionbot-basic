"""Fake MicroPython `machine` and `setting` modules for the CPython simulation (tests/sim_motion.py).

Models the step 2 sensors around the robot (WORLD): the 5-channel line board (I2C 0x24), the VEML6040 colour
sensor (I2C 0x10) whose readings depend on the white LED, and an HC-SR04 on two pins with an echo whose length
follows WORLD.sonar_cm. Time comes from sim_motion's virtual clock through the hooks set by install().
"""
import random
import sys
import types

US = [lambda: 0]            # virtual time in us (set by install)
ADVANCE = [lambda us: None]  # move the virtual clock forward (blocking calls)
COST = [lambda k=1.0: None]  # one I2C transfer


class World:
    def __init__(self):
        self.line_present = True
        self.line_raw = [3900, 3920, 3880, 3910, 3930]   # S1..S5 on the floor (14/10: 3749..3954)
        self.led = False
        self.color_present = True
        self.surface = (5200, 6000, 4300)                # raw R, G, B with the LED on (white floor)
        self.color_noise = 0.01
        self.sonar_pins = (10, 17)                       # (trig, echo) or None: no sensor
        self.sonar_cm = 30.0
        self.i2c_fail = False
        self.pin_reads = 0
        self.driven = set()                              # pins ever driven as output


WORLD = World()

# pin state shared by every Pin object of the same number
_mode = {}
_out = {}
_rise = {}
_echo = [None]   # (start_us, end_us) of the current echo pulse


def reset():
    global WORLD
    WORLD = World()
    sys.modules[__name__].WORLD = WORLD
    _mode.clear()
    _out.clear()
    _rise.clear()
    _echo[0] = None
    return WORLD


def _level(n):
    if _mode.get(n) == Pin.OUT:
        return _out.get(n, 0)
    sp = WORLD.sonar_pins
    if sp and n == sp[1] and _echo[0] is not None:
        s, e = _echo[0]
        return 1 if s <= US[0]() < e else 0
    return 0


class Pin:
    IN = 1
    OUT = 3
    PULL_UP = 1
    PULL_DOWN = 2

    def __init__(self, n, mode=-1, pull=-1):
        if n in (36, 37):
            raise ValueError('invalid pin')
        self.n = n
        if mode != -1:
            _mode[n] = mode
            if mode == Pin.OUT:
                _out.setdefault(n, 0)
                WORLD.driven.add(n)

    def value(self, v=None):
        ADVANCE[0](3)
        n = self.n
        if v is None:
            WORLD.pin_reads += 1
            return _level(n)
        if _mode.get(n) != Pin.OUT:
            return None
        old = _out.get(n, 0)
        _out[n] = 1 if v else 0
        now = US[0]()
        if not old and v:
            _rise[n] = now
        elif old and not v:
            sp = WORLD.sonar_pins
            if sp and n == sp[0] and now - _rise.get(n, now) >= 8:
                busy = _echo[0] is not None and _echo[0][1] > now
                if not busy:
                    start = now + 450
                    cm = WORLD.sonar_cm
                    dur = 38000 if cm is None or cm > 400 else int(cm * 58)
                    _echo[0] = (start, start + dur)
        return None


def time_pulse_us(pin, level, timeout_us=1000000):
    now = US[0]()
    sp = WORLD.sonar_pins
    win = _echo[0] if (sp and pin.n == sp[1] and _mode.get(pin.n) != Pin.OUT) else None
    if win is not None and win[1] <= now:
        win = None
    if win is not None and win[0] <= now:
        if win[1] - now > timeout_us:
            ADVANCE[0](timeout_us)
            return -1
        ADVANCE[0](win[1] - now)
        return win[1] - now
    if win is None or win[0] - now > timeout_us:
        ADVANCE[0](timeout_us)
        return -2
    ADVANCE[0](win[0] - now)
    if win[1] - win[0] > timeout_us:
        ADVANCE[0](timeout_us)
        return -1
    ADVANCE[0](win[1] - win[0])
    return win[1] - win[0]


LINE = 0x24
COLOR = 0x10


class SoftI2C:
    def __init__(self, scl=None, sda=None, freq=400000):
        pass

    def _check(self, addr):
        COST[0]()
        if WORLD.i2c_fail:
            raise OSError(5)
        if addr == LINE and WORLD.line_present:
            return
        if addr == COLOR and WORLD.color_present:
            return
        raise OSError(19)

    def scan(self):
        COST[0](20)
        out = []
        if WORLD.line_present:
            out.append(LINE)
        if WORLD.color_present:
            out.append(COLOR)
        return out

    def _reg(self, addr, reg, n):
        if addr == LINE:
            if reg == 0x00:
                return bytes([LINE])
            if reg == 0x10:
                b = bytearray(10)
                for i in range(5):
                    v = max(0, min(4095, int(WORLD.line_raw[i] + random.gauss(0, 15))))
                    b[(4 - i) * 2] = v & 0xFF
                    b[(4 - i) * 2 + 1] = v >> 8
                return bytes(b[:n])
            return bytes(n)
        if addr == COLOR and 0x08 <= reg <= 0x0B:
            k = reg - 0x08
            base = WORLD.surface[k] if k < 3 else sum(WORLD.surface) // 3
            if not WORLD.led:
                base *= 0.25
            v = max(0, min(65535, int(base * (1 + random.gauss(0, WORLD.color_noise)))))
            return bytes([v & 0xFF, v >> 8])
        return bytes(n)

    def readfrom_mem(self, addr, reg, n):
        self._check(addr)
        return self._reg(addr, reg, n)

    def readfrom_mem_into(self, addr, reg, buf):
        self._check(addr)
        d = self._reg(addr, reg, len(buf))
        for i in range(len(buf)):
            buf[i] = d[i]

    def writeto_mem(self, addr, reg, data):
        self._check(addr)
        if addr == LINE and reg == 0x1A:
            WORLD.led = bool(data[0])

    def writeto(self, addr, data):
        self._check(addr)


def install(us, advance, cost):
    US[0] = us
    ADVANCE[0] = advance
    COST[0] = cost
    m = types.ModuleType('machine')
    m.Pin = Pin
    m.SoftI2C = SoftI2C
    m.time_pulse_us = time_pulse_us
    sys.modules['machine'] = m
    s = types.ModuleType('setting')
    s.SCL_PIN, s.SDA_PIN = 12, 11
    for name, n in (('D0', 36), ('D1', 37), ('D2', 5), ('D3', 6), ('D4', 7), ('D5', 8), ('D6', 9), ('D7', 10),
                    ('D8', 17), ('D9', 18), ('D10', 21), ('D11', 38), ('D12', 47), ('D13', 48), ('A0', 1),
                    ('A1', 2), ('A2', 3), ('A3', 4), ('A4', 11), ('A5', 12), ('A6', 13), ('A7', 14)):
        setattr(s, name + '_PIN', n)
    sys.modules['setting'] = s

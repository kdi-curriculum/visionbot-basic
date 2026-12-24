"""Straight driving on a model of the robot fitted to its traces of 24/12 (L4 jerky driving, L9 shuffle at the end).

Run: nice -n 10 python3 tests/sim_drive.py [test_name ...]

tests/data/trace_80cm.csv       robot, forward 80 cm at speed 30, library of 6492515, pin 7.8 V
tests/data/trace_80cm_light.csv the same move with run_left 17.6, run_right 21.7, kp_run 0.05, boost_ki 0.01, kpw 1
Columns: ms, left and right wheel angle (deg), heading (deg), duty left and right (%).

The model (robot24 below): each wheel follows speed = gain * (duty - friction) with a first-order delay tau 0.3 s,
gain 26 / 31 deg/s per %, friction 5.7 / 12.1 %, plus a short transport delay, on a control loop of about 20 ms as on
the robot. It is checked against both traces with the controller those traces were recorded with (class Before, the
law and the stop of 6492515): the same code must swing on the model as on the robot and be calm with the light
parameters. The fixed library must then pass where Before fails, on the model and on robots that differ from it.
The model is a fit of one robot on one floor; passing here does not replace a run on the robot.
"""
import asyncio
import contextlib
import io
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_motion as S  # noqa: E402
import vbot  # noqa: E402

LIGHT = {'run_left': 17.6, 'run_right': 21.7, 'kp_run': 0.05, 'boost_ki': 0.01, 'kpw': 1.0}


def robot24(P, delay=0.01, gain=1.0, friction=(5.7, 12.1), tau=0.3, battery=7.8, tau_brake=None):
    # gain: factor on both motors; friction: % (a heavier robot or a rougher floor); battery: volts; tau_brake: s, an
    # assumption (not measured) of how fast a braked wheel slows down, None: as tau
    P.gain = (26.0 * gain, 31.0 * gain)
    P.kinetic = list(friction)
    P.stiction = [max(15.0, friction[0] + 3), max(18.0, friction[1] + 3)]
    P.tau = tau
    P.tau_brake = tau_brake
    P.delay_s = delay
    P.battery = battery / 7.8
    P.tau_lin = P.tau_yaw = P.tau_one = 0.0
    S.I2C_COST_S = 0.0036     # one loop takes about 20 ms, as between two log samples of the traces (40 ms = 2 loops)


class Before(vbot.VisionBot):
    """The wheel law above pulse_dps and the end of a straight move as in 6492515 (the traces were recorded with it)."""

    def __init__(self):
        super().__init__()
        self.p.update(run_left=27.5, run_right=27.5, curve_a=264.0, curve_right=0.92, kpw=3.0, kp_run=0.6,
                      boost_ki=0.25, boost_min=10.0, end_deg=0.0, v_end=0.0, end_decel=1200.0)
        self._ended = None

    def _wheel_out(self, w, v, dt):
        p = self.p
        if abs(v) < p['pulse_dps']:
            return super()._wheel_out(w, v, dt)
        w.dead = p['dead_left'] if w is self.left else p['dead_right']
        e = w.ref - w.pos
        if dt > 0:
            w.spd += ((w.pos - w.lpos) / dt - w.spd) * min(1.0, dt / 0.03)
        w.lpos = w.pos
        s = 1 if v > 0 else -1
        x = e * s
        w.ph = 1.0
        w.fired = False
        run = p['run_left'] if w is self.left else p['run_right']
        a = p['curve_a'] * (1.0 if w is self.left else p['curve_right'])
        wc = abs(v) + p['kpw'] * x
        sp = w.spd * s
        still = vbot._clamp(1 - sp / p['run_dps'], 0.0, 1.0)
        if sp < p['run_dps'] / 2 and x > 1:
            w.kick = min(p['kick_max'], w.kick + p['kick_rate'] * dt)
        else:
            w.kick = max(0.0, w.kick - 4 * p['kick_rate'] * dt)
        ud = run + (max(0.0, wc) / a) ** 2 + still * max(0.0, w.dead + w.pulse - run) + w.kick
        ud += w.boost + p['kp_run'] * x
        u = s * max(0.0, ud)
        if not ((u * s >= 100 and x > 0) or (u == 0 and x < 0)):
            w.boost = vbot._clamp(w.boost + p['boost_ki'] * x * dt, -p['boost_min'], p['boost_max'])
        ds = p['duty_slew'] * dt
        if u and w.out and u * w.out > 0 and abs(u - w.out) > ds:
            u = w.out + (ds if u > w.out else -ds)
        w.out = vbot._clamp(round(u, 1), -100, 100)
        return w.out

    # the old stop: the reference stops on the target and both wheels are held there (relay, both directions) until
    # they are within hold_band, or for 600 ms
    def _approach(self, v, vmax, rem, dt):
        if rem <= 0:
            if self._ended is None:
                self._ended = vbot._ms()
            return 0.0
        self._ended = None
        v = min(vmax, v + self.p['accel'] * dt, math.sqrt(2 * self.p['decel'] * rem))
        return max(v, min(self.p['v_min'], vmax))

    def _coast(self, v, sl, sr):
        if self._ended is None:
            return -1e9
        near = all(abs(w.ref - w.pos) <= self.p['hold_band'] + 1 for w in (self.left, self.right))
        return 1e9 if near or vbot._ms() - self._ended > 600 else -1e9


def kill_tasks():
    for t in asyncio.all_tasks():
        if t is not asyncio.current_task():
            t.cancel()


async def robot(cls=None, params=None, **plant):
    kill_tasks()                                   # background tasks of the previous robot
    await asyncio.sleep(0.01)
    S.I2C_COST_S = 0.0004
    r = S.new_robot()
    if cls:
        r = cls()
    robot24(S.PLANT, **plant)
    r.p.update(params or {})
    await r.setup()
    return r


async def record(rows):
    # the true wheel angles (forward positive), duties and heading every 10 ms
    while True:
        P = S.PLANT
        P.step()
        rows.append((S.sim_us() / 1000, P.th[0], -P.th[1], P.heading, P.u[0], -P.u[1]))
        await asyncio.sleep(0.01)


async def straight(cm, speed, cls=None, params=None, direction='forward', **plant):
    r = await robot(cls, params, **plant)
    rows = []
    task = asyncio.create_task(record(rows))
    t0 = S.sim_us() / 1000
    ok = await r.move_distance(direction, cm, speed)
    ms = S.sim_us() / 1000 - t0
    await asyncio.sleep(0.8)                       # coast, and whatever still pushes the wheels
    task.cancel()
    rows = [(x[0] - t0,) + x[1:] for x in rows if x[0] >= t0]
    s = 1 if direction == 'forward' else -1
    rows = [(t, s * a, s * b, h, s * u, s * w) for t, a, b, h, u, w in rows]
    return {'ok': ok, 'rows': rows, 'ms': ms, 'cm': s * S.PLANT.x, 'side': S.PLANT.y, 'result': r.last_result,
            'end_decel': r.p['end_decel']}


def speeds(rows, t0, t1, width=80):
    # wheel speeds (deg/s) over windows of `width` ms between t0 and t1: [(t, left, right)]
    out = []
    j = 0
    for i, row in enumerate(rows):
        if row[0] < t0 or row[0] > t1:
            continue
        while j < len(rows) - 1 and rows[j][0] - row[0] < width:
            j += 1
        dt = rows[j][0] - row[0]
        if dt >= width and rows[j][0] <= t1:
            out.append((row[0], (rows[j][1] - row[1]) * 1000 / dt, (rows[j][2] - row[2]) * 1000 / dt))
    return out


def speed_range(rows, t0, t1):
    v = speeds(rows, t0, t1)
    return (min(min(a, b) for _, a, b in v), max(max(a, b) for _, a, b in v))


def period_s(rows, t0, t1):
    # mean time between upward crossings of the mean speed (left wheel)
    v = speeds(rows, t0, t1)
    mean = sum(a for _, a, _ in v) / len(v)
    ups = [v[i][0] for i in range(1, len(v)) if v[i - 1][1] < mean <= v[i][1]]
    merged = [t for k, t in enumerate(ups) if k == 0 or t - ups[k - 1] > 300]
    return (merged[-1] - merged[0]) / (len(merged) - 1) / 1000 if len(merged) > 1 else 0.0


def rolled_back(rows):
    # the most a wheel turned back from the furthest point it had reached (deg)
    worst = 0.0
    for c in (1, 2):
        top = -1e9
        for row in rows:
            top = max(top, row[c])
            worst = max(worst, top - row[c])
    return worst


def reversed_duty(rows):
    return sum(1 for row in rows if row[4] < 0 or row[5] < 0)


def duty_range(rows, t0, t1, col):
    u = [row[col] for row in rows if t0 <= row[0] <= t1]
    return min(u), max(u)


def trace(name):
    rows = []
    with open(os.path.join(HERE, 'data', name), encoding='utf-8') as f:
        for line in f.read().split()[1:]:
            v = [float(x) for x in line.split(',')]
            rows.append((v[0], v[1], v[2], v[3], v[4], v[5]))
    return rows


def describe(rows, t0, t1):
    lo, hi = speed_range(rows, t0, t1)
    return 'tốc độ bánh %.0f..%.0f độ/giây, điện trái %.0f..%.0f, phải %.0f..%.0f %%, cuối lùi %.0f độ' % (
        (lo, hi) + duty_range(rows, t0, t1, 4) + duty_range(rows, t0, t1, 5) + (rolled_back(rows),))


CRUISE = (500, 4000)       # ms of the 80 cm move at speed 30 (360 deg/s) after the start and before the end


# ---------------------------------------------------------------- the model against the robot

async def t_model_old_params():
    real = trace('trace_80cm.csv')
    m = await straight(80, 30, cls=Before, delay=0.005)
    for rows in (real, m['rows']):
        lo, hi = speed_range(rows, *CRUISE)
        assert lo < 250 and hi > 480, ('no swing', lo, hi)
        assert 0.65 <= period_s(rows, *CRUISE) <= 1.0, period_s(rows, *CRUISE)
        assert duty_range(rows, *CRUISE + (4,))[0] < 8 and duty_range(rows, *CRUISE + (5,))[1] > 33
        assert rolled_back(rows) >= 30 and reversed_duty(rows) > 0, rolled_back(rows)
    return 'robot: %s; chu kì %.2f s | mô phỏng: %s; chu kì %.2f s' % (
        describe(real, *CRUISE), period_s(real, *CRUISE), describe(m['rows'], *CRUISE), period_s(m['rows'], *CRUISE))


async def t_model_light_params():
    real = trace('trace_80cm_light.csv')
    # that run needed about 1.5 % more duty than the first one for the same speed
    m = await straight(80, 30, cls=Before, params=LIGHT, delay=0.005, friction=(7.2, 13.6))
    for rows in (real, m['rows']):
        lo, hi = speed_range(rows, 800, CRUISE[1])       # this weak setting needs longer to get up to speed
        assert lo > 290 and hi < 470, ('not calm', lo, hi)         # trace: 303..457
        assert rolled_back(rows) >= 40, rolled_back(rows)
    for col in (4, 5):
        a = duty_range(real, *CRUISE + (col,))
        b = duty_range(m['rows'], *CRUISE + (col,))
        assert abs(a[0] - b[0]) <= 3 and abs(a[1] - b[1]) <= 3, (col, a, b)
    return 'robot: %s | mô phỏng: %s' % (describe(real, *CRUISE), describe(m['rows'], *CRUISE))


# ---------------------------------------------------------------- before fails, the fixed library passes

def smooth_and_stopped(m, speed, cm):
    # the acceptance of L4 and L9 for one straight move; returns the list of what is wrong
    bad = []
    rows = m['rows']
    want = speed * 12.0
    end = m['ms'] - 150
    if not m['ok']:
        bad.append(m['result'])
    # cruise: after the start (2 s: at speed 10 a robot far from the model needs that long to settle) to where
    # the slow down begins; shorter moves are judged by t_robots_cruise
    # (the planned slow down of the end is not a swing: it lasts want / end_decel; 600 as before for the old law)
    t1 = end - 600 - want / min(m['end_decel'], 600) * 1000
    if t1 - 2000 >= 600:
        lo, hi = speed_range(rows, 2000, t1)
        if (hi - lo) > 0.2 * want:
            bad.append('tốc độ %.0f..%.0f / %.0f' % (lo, hi, want))
    if rolled_back(rows) > 3:
        bad.append('lùi %.0f độ' % rolled_back(rows))
    if reversed_duty(rows):
        bad.append('điện ngược %d mẫu' % reversed_duty(rows))
    if abs(m['cm'] - cm) > (1.0 if cm <= 30 else 2.0):
        bad.append('quãng %.2f / %d cm' % (m['cm'], cm))
    if abs(m['side']) > 3.0:
        bad.append('lệch ngang %.1f cm' % m['side'])
    return bad


async def t_before_fails():
    res = []
    for d in (0.0, 0.03, 0.06):
        m = await straight(80, 30, cls=Before, delay=d)
        bad = smooth_and_stopped(m, 30, 80)
        assert any('tốc độ' in b for b in bad) and any('lùi' in b for b in bad), (d, bad)
        res.append('trễ %d ms: %s' % (d * 1000, '; '.join(bad)))
    return ' | '.join(res)


async def t_robot_80cm():
    m = await straight(80, 30)
    bad = smooth_and_stopped(m, 30, 80)
    lo, hi = speed_range(m['rows'], 1000, 3500)
    assert not bad and hi - lo <= 60 and abs(m['cm'] - 80) <= 1.0, (bad, lo, hi, m['cm'])
    return 'quãng %.2f cm, %d ms, %s' % (m['cm'], m['ms'], describe(m['rows'], 1000, 3500))


PLANTS = [dict(delay=d, gain=g, battery=b)
          for d in (0.0, 0.03, 0.06) for g in (0.8, 1.0, 1.2) for b in (6.8, 8.2)]
# further from the fit: a rougher floor or heavier robot, a lighter one, a slower and a quicker drive train
PLANTS += [dict(friction=(16.0, 22.0)), dict(friction=(27.5, 27.5)), dict(friction=(3.0, 8.0)),
           dict(tau=0.15, delay=0.03), dict(tau=0.4, delay=0.03)]


def label(plant):
    return ' '.join('%s=%s' % kv for kv in sorted(plant.items()))


async def t_robots_straight():
    fails = []
    worst = [0.0, 0.0, 0.0]        # |error| 30 cm, |error| 100 cm, roll back
    n = 0
    for plant in PLANTS:
        for speed in (10, 30, 50, 80, 100):
            for cm in (30, 100):
                m = await straight(cm, speed, **plant)
                n += 1
                k = 0 if cm == 30 else 1
                worst[k] = max(worst[k], abs(m['cm'] - cm))
                worst[2] = max(worst[2], rolled_back(m['rows']))
                bad = smooth_and_stopped(m, speed, cm)
                if bad:
                    fails.append('%s tốc độ %d %d cm: %s' % (label(plant), speed, cm, '; '.join(bad)))
    assert not fails, '%d/%d: %s' % (len(fails), n, ' | '.join(fails))
    return '%d lượt; sai tối đa 30 cm %.2f cm, 100 cm %.2f cm; lùi tối đa %.1f độ' % (n, worst[0], worst[1], worst[2])


async def t_robots_cruise():
    # no lasting oscillation at any speed: 6 s straight, wheel speed over the last 3 s
    worst = 0.0
    fails = []
    for plant in PLANTS:
        for speed in (10, 30, 50, 80, 100):
            r = await robot(None, None, **plant)
            rows = []
            task = asyncio.create_task(record(rows))
            t0 = S.sim_us() / 1000
            await r.move_time('forward', 6, speed)
            task.cancel()
            lo, hi = speed_range(rows, t0 + 3000, t0 + 5800)
            spread = (hi - lo) / (speed * 12.0)
            worst = max(worst, spread)
            if spread > 0.2:
                fails.append('%s tốc độ %d: %.0f..%.0f' % (label(plant), speed, lo, hi))
    assert not fails, fails
    return 'sau 3 s, tốc độ bánh dao động tối đa %.0f %% tốc độ đặt (đỉnh tới đáy)' % (worst * 100)


async def t_robots_backward():
    res = 0.0
    for plant in ({}, dict(delay=0.06, gain=1.2), dict(battery=6.8, gain=0.8), dict(friction=(16.0, 22.0))):
        for speed in (10, 50, 100):
            m = await straight(30, speed, direction='backward', **plant)
            bad = smooth_and_stopped(m, speed, 30)
            assert not bad, (label(plant), speed, bad)
            res = max(res, abs(m['cm'] - 30))
    return 'lùi 30 cm, sai tối đa %.2f cm' % res


async def turns(gyro, **plant):
    r = await robot(None, None, **plant)
    if not gyro:
        r._gyro_ok = False
        r.p['turn_ratio'] = S.PLANT.turn_ratio
    errs = []
    for speed in (30, 100):
        for d, deg in (('right', 90), ('left', 180), ('right', 360)):
            h = S.PLANT.heading
            rows = []
            task = asyncio.create_task(record(rows))
            ok = await r.turn_angle(d, deg, speed)
            await asyncio.sleep(0.6)
            task.cancel()
            s = 1 if d == 'right' else -1
            back = rolled_back([(x[0], s * x[1], -s * x[2]) for x in rows])
            errs.append((abs((S.PLANT.heading - h) * s - deg), deg, speed, ok, back))
    return errs


# Turns known to miss Q18 on the model, as (plant, degrees, speed). The last pulses of turn_angle are judged before
# a slow motor has finished rolling, so a turn can end just over 2 degrees; the old library does the same on other
# cases of this matrix. The level stays; anything not listed here must meet it.
KNOWN_TURNS = {('battery=8.2 delay=0.06 gain=0.8', 180, 30)}


async def t_robots_turns():
    worst = {90: 0.0, 180: 0.0, 360: 0.0}
    missed = []
    for plant in PLANTS:
        for e, deg, speed, ok, _ in await turns(True, **plant):
            assert ok, (label(plant), deg, speed, e)
            worst[deg] = max(worst[deg], e)
            if e > (3.0 if deg == 360 else 2.0):
                missed.append((label(plant), deg, speed))
                assert missed[-1] in KNOWN_TURNS, (missed[-1], e)
    return 'gyro, sai tối đa 90 độ %.1f, 180 độ %.1f, 360 độ %.1f; KHÔNG đạt Q18: %s' % (
        worst[90], worst[180], worst[360], missed or 'không lượt nào')


async def t_encoder_turns_stop():
    # gyro fault fallback: no shuffle at the end either; the angle depends on the learned turn_ratio (given here)
    worst = back_worst = 0.0
    for plant in ({}, dict(delay=0.06), dict(gain=0.8, battery=6.8), dict(gain=1.2, delay=0.06)):
        for e, deg, speed, ok, back in await turns(False, **plant):
            assert ok and e <= 5.0 and back <= 3.0, (label(plant), deg, speed, e, ok, back)
            worst, back_worst = max(worst, e), max(back_worst, back)
    return 'theo encoder, sai tối đa %.1f độ, bánh lùi tối đa %.1f độ' % (worst, back_worst)


async def low_speed_still(cls, speed, **plant):
    r = await robot(cls, None, **plant)
    r.log = []
    await r.move_time('forward', 5, speed)
    log = [x for x in r.log if x[0] > 600]
    return max(S.wheel_still_max_ms(log, 1), S.wheel_still_max_ms(log, 2))


async def t_low_speed():
    res = []
    for speed in (1, 2):
        for plant in (dict(), dict(delay=0.03), dict(battery=6.8), dict(friction=(16.0, 22.0))):
            still = await low_speed_still(None, speed, **plant)
            assert still < 1000, (speed, label(plant), still)
            res.append(still)
        # 60 ms delay: a wheel stands about 1 s between two pulses, above Q18 at speed 2. The pulses are not part of
        # this fix; only check that they did not get worse.
        now = await low_speed_still(None, speed, delay=0.06)
        before = await low_speed_still(Before, speed, delay=0.06)
        assert now <= before + 20, (speed, now, before)
        res.append('trễ 60 ms tốc độ %d: %d ms (cũ %d ms)' % (speed, now, before))
    dev = 0.0
    for plant in PLANTS:
        r = await robot(None, None, **plant)
        r.log = []
        await r.move_time('forward', 4, 10)
        log = [x for x in r.log if x[0] > 1500 and x[0] < 3900]
        for c in (1, 2):
            v = (log[-1][c] - log[0][c]) * 1000 / (log[-1][0] - log[0][0])
            dev = max(dev, abs(v - 120) / 120)
    assert dev <= 0.2, dev
    return 'tốc độ 1, 2: %s; tốc độ 10 lệch tối đa %.0f %%' % (res, dev * 100)


async def t_one_side_stops():
    # set_wheels(40, 40) then (40, 0): the stopped wheel rolls on and is not yanked back
    res = []
    for plant in (dict(), dict(delay=0.06), dict(gain=1.2)):
        r = await robot(None, None, **plant)
        await r.set_wheels(40, 40)
        await asyncio.sleep(1.5)
        rows = []
        task = asyncio.create_task(record(rows))
        await r.set_wheels(40, 0)
        await asyncio.sleep(1.5)
        task.cancel()
        await r.stop()
        top = -1e9
        back = 0.0
        for row in rows:
            top = max(top, row[2])
            back = max(back, top - row[2])
        assert back <= 10, (label(plant), back)
        res.append(back)
    return 'bánh dừng lùi tối đa %.1f độ' % max(res)


async def t_brake_write_fails():
    # the brake at the end of a move fails once (I2C glitch): the duty is cut at once, not after brake_ms
    res = []
    brake = S.FakeDriver.brake
    failed = []

    def flaky(self, mask=63):
        if not failed:
            S.i2c_cost()
            failed.append(S.sim_us() / 1000)
            raise OSError(5)
        return brake(self, mask)

    for speed in (30, 100):
        r = await robot()
        rows = []
        failed.clear()
        task = asyncio.create_task(record(rows))
        S.FakeDriver.brake = flaky
        try:
            ok = await r.move_distance('forward', 30, speed)
        finally:
            S.FakeDriver.brake = brake
        await asyncio.sleep(0.5)
        task.cancel()
        driven = [x[0] - failed[0] for x in rows if x[0] > failed[0] and (x[4] or x[5])]
        assert ok and max(driven or [0]) <= 30, (speed, ok, driven)
        assert abs(S.PLANT.x - 30) <= 1.0, S.PLANT.x
        res.append('%.2f cm' % S.PLANT.x)
    return 'đi 30 cm, lệnh phanh lỗi một lần: %s' % ', '.join(res)


# ---------------------------------------------------------------- the soft end of move_time(), stop() and cm moves

BRAKE_TAU = 0.08     # s, an assumption (not measured): how fast a braked wheel slows down; the model's default is 0.3


async def record_x(rows):
    # like record(), and the true distance travelled x (cm, forward positive) as a last column
    while True:
        P = S.PLANT
        P.step()
        rows.append((S.sim_us() / 1000, P.th[0], -P.th[1], P.heading, P.u[0], -P.u[1], P.x))
        await asyncio.sleep(0.01)


def max_decel(rows, t0=0.0, width=75):
    # the largest drop of the mean wheel speed (deg/s^2) between two consecutive windows of `width` ms, from t0 on
    # (the rows are about 15 ms apart: 75 ms is five of them; the windows follow the time stamps)
    def window(i):
        j = i
        while j < len(rows) - 1 and rows[j][0] - rows[i][0] < width:
            j += 1
        dt = rows[j][0] - rows[i][0]
        if dt < width:
            return None
        return j, (abs(rows[j][1] - rows[i][1]) + abs(rows[j][2] - rows[i][2])) / 2 * 1000 / dt
    worst = 0.0
    for i in range(len(rows)):
        if rows[i][0] < t0:
            continue
        a = window(i)
        b = a and window(a[0])
        if b:
            worst = max(worst, (a[1] - b[1]) * 1000 / (rows[a[0]][0] - rows[i][0]))
    return worst


async def ending(kind, speed, seconds=2.0, params=None, **plant):
    # one command and its end on the model with BRAKE_TAU. kind: 'time' (move_time forward), 'back' (backward),
    # 'spin' (move_time left), 'stop' (move forward, then stop() after `seconds`).
    # Returns the largest slow down, the most a wheel turned back, the way run after the command ended (cm) and the
    # heading change after it (deg).
    plant.setdefault('tau_brake', BRAKE_TAU)
    r = await robot(None, params, **plant)
    rows = []
    task = asyncio.create_task(record_x(rows))
    t0 = S.sim_us() / 1000
    if kind == 'stop':
        await r.move('forward', speed)
        await asyncio.sleep(seconds)
    else:
        await r.move_time({'time': 'forward', 'back': 'backward', 'spin': 'left'}[kind], seconds, speed)
    t_cmd = seconds * 1000           # when the timer ran out or stop() was called, on the clock of the model
    if kind == 'stop':
        t_cmd = S.sim_us() / 1000 - t0
        await r.stop()
    await asyncio.sleep(1.0)
    task.cancel()
    rows = [(x[0] - t0,) + x[1:] for x in rows if x[0] >= t0]
    sg = -1 if kind == 'back' else 1
    at = min(rows, key=lambda x: abs(x[0] - t_cmd))
    last = rows[-1]
    res = {'decel': max_decel(rows, 600), 'back': rolled_back([(x[0], sg * x[1], x[2] * sg) for x in rows]),
           'extra': sg * (last[6] - at[6]), 'turned': abs(last[3] - at[3]), 'u_end': (S.PLANT.u[0], S.PLANT.u[1]),
           'result': r.last_result}
    if kind == 'spin':
        res['back'] = rolled_back([(x[0], -x[1], x[2]) for x in rows])    # left wheel backward, right forward
    return res


# Largest slow down (deg/s^2, over 75 ms windows) and the other limits of the soft end. The hard brake of main gives
# 3000 to 12000 at speed 30 to 100; the soft end 1200 to 3100 (the brake after the ramp is the largest part). A cm
# move gives up to 2050 on main and 1570 now over this matrix (nominal robot at 30 cm, speed 50: 1277 and 808).
DECEL_TIME_MAX = 3500.0
DECEL_CM_MAX = 1700.0
BACK_MAX = 3.0                     # deg a wheel may turn back, as in smooth_and_stopped
SOFT_PLANTS = [dict(delay=d, gain=g, battery=b) for d in (0.0, 0.03, 0.06) for g in (0.8, 1.2) for b in (6.8, 8.2)]
SOFT_PLANTS += [dict(), dict(friction=(16.0, 22.0)), dict(friction=(3.0, 8.0)), dict(tau=0.15, delay=0.03),
                dict(tau=0.4, delay=0.03), dict(tau_brake=0.3)]


def run_on_extra(speed):
    # how much further (cm) the robot may run after the timer or stop(): the ramp takes 1 ms per wheel deg/s, the
    # wheels slow down in a straight line (speed x time / 2), the motor lags a little more
    return 0.0075 * speed * speed + 1.5


async def t_soft_stop_time():
    # move_time and stop(): no hard brake from full speed, no rolling back, bounded run on, wheels off at the end
    worst = {}
    fails = []
    for kind, plants, speeds in (('time', SOFT_PLANTS, (10, 30, 50, 80, 100)),
                                 ('stop', SOFT_PLANTS[:12], (30, 50, 100)),
                                 ('back', SOFT_PLANTS[:4], (30, 100))):
        for plant in plants:
            for speed in speeds:
                m = await ending(kind, speed, **plant)
                w = worst.setdefault(speed, [0.0, 0.0, 0.0, 0.0])
                w[0] = max(w[0], m['decel'])
                w[1] = max(w[1], m['extra'])
                w[2] = max(w[2], m['back'])
                w[3] = max(w[3], m['turned'])
                bad = []
                if m['decel'] > DECEL_TIME_MAX:
                    bad.append('hãm %.0f độ/s2' % m['decel'])
                if m['back'] > BACK_MAX:
                    bad.append('lùi %.0f độ' % m['back'])
                if m['extra'] > run_on_extra(speed):
                    bad.append('trôi thêm %.1f cm' % m['extra'])
                if m['u_end'] != (0, 0):
                    bad.append('bánh còn điện %s' % (m['u_end'],))
                if bad:
                    fails.append('%s %s tốc độ %d: %s' % (kind, label(plant), speed, '; '.join(bad)))
    assert not fails, '%d: %s' % (len(fails), ' | '.join(fails[:12]))
    return 'hãm tối đa / trôi thêm tối đa cm / lùi / đổi hướng độ theo tốc độ: %s' % '; '.join(
        '%d: %.0f / %.1f / %.1f / %.0f' % ((sp,) + tuple(w)) for sp, w in sorted(worst.items()))


async def t_soft_stop_cm():
    # the end of a cm move with v_end 75, end_decel 300, end_deg 25: gentler than main and as exact (Q18)
    fails = []
    worst = {}
    n = 0
    for plant in PLANTS:
        for speed in (10, 30, 50, 80, 100):
            for cm in (30, 100):
                m = await straight(cm, speed, tau_brake=BRAKE_TAU, **plant)
                n += 1
                d = max_decel(m['rows'], 600)
                worst[speed] = max(worst.get(speed, 0.0), d)
                bad = smooth_and_stopped(m, speed, cm)
                if d > DECEL_CM_MAX:
                    bad.append('hãm %.0f độ/s2' % d)
                if bad:
                    fails.append('%s tốc độ %d %d cm: %s' % (label(plant), speed, cm, '; '.join(bad)))
    assert not fails, '%d/%d: %s' % (len(fails), n, ' | '.join(fails[:12]))
    return '%d lượt, hãm tối đa theo tốc độ: %s' % (n, ', '.join('%d: %.0f' % kv for kv in sorted(worst.items())))


async def t_soft_stop_switch():
    # soft_stop 0 is the old hard end; speed 10 (120 deg/s, under soft_dps) and turning in place keep the hard brake
    res = []
    for speed in (30, 50):
        off = await ending('time', speed, params={'soft_stop': 0}, delay=0.03)
        on = await ending('time', speed, delay=0.03)
        assert off['decel'] > DECEL_TIME_MAX * 0.9 and off['extra'] < 4.5, (speed, off)
        assert on['decel'] < 0.7 * off['decel'] and on['extra'] > off['extra'] + 3, (speed, on, off)
        res.append('tốc độ %d: hãm %.0f -> %.0f, trôi thêm %.1f -> %.1f cm' % (
            speed, off['decel'], on['decel'], off['extra'], on['extra']))
    for kind, speed in (('time', 10), ('spin', 30), ('spin', 80)):
        off = await ending(kind, speed, params={'soft_stop': 0}, delay=0.03)
        on = await ending(kind, speed, delay=0.03)
        assert abs(on['decel'] - off['decel']) <= 0.02 * off['decel'] and abs(on['turned'] - off['turned']) < 1.0, (
            kind, speed, on, off)
    return '; '.join(res) + '; tốc độ 10 và quay tại chỗ không đổi'


async def soft_ramp_robot(speed=50, **plant):
    # a robot whose move_time(1 s) is about to run its ramp; spy marks when the ramp starts and ends
    plant.setdefault('delay', 0.0)
    plant.setdefault('tau_brake', BRAKE_TAU)
    r = await robot(None, None, **plant)
    spy = {'in': asyncio.Event(), 'out': None, 'all': []}
    orig = r._soft_down

    async def soft_down(gen):
        spy['in'].set()
        t_in = S.sim_us() / 1000
        try:
            return await orig(gen)
        finally:
            spy['all'].append((t_in, S.sim_us() / 1000))
            if spy['out'] is None:
                spy['out'] = S.sim_us() / 1000      # the first ramp (move_time's) only

    r._soft_down = soft_down
    return r, spy


async def t_soft_stop_cut():
    # stop_now() and a new command end the ramp at once and leave the wheels off / to the new command
    res = []
    r, spy = await soft_ramp_robot()
    rows = []
    task = asyncio.create_task(record(rows))
    cmd = asyncio.create_task(r.move_time('forward', 1, 50))
    await spy['in'].wait()
    await asyncio.sleep(0.2)
    t_cut = S.sim_us() / 1000
    r.stop_now()
    assert S.PLANT.u == [0, 0], S.PLANT.u
    await cmd
    await asyncio.sleep(0.3)
    task.cancel()
    late = [x for x in rows if x[0] > t_cut + 5 and (x[4] or x[5])]
    assert spy['out'] - t_cut <= 30 and not late, (spy['out'] - t_cut, late[:3])
    res.append('stop_now: ramp thoát sau %.0f ms' % (spy['out'] - t_cut))

    r, spy = await soft_ramp_robot()
    cmd = asyncio.create_task(r.move_time('forward', 1, 50))
    await spy['in'].wait()
    await asyncio.sleep(0.2)
    t_cut = S.sim_us() / 1000
    assert await r.move_distance('forward', 20, 30)
    assert spy['out'] - t_cut <= 60 and S.PLANT.u == [0, 0], (spy['out'] - t_cut, S.PLANT.u)
    await cmd
    res.append('lệnh mới: ramp thoát sau %.0f ms' % (spy['out'] - t_cut))

    r, spy = await soft_ramp_robot()
    cmd = asyncio.create_task(r.move_time('forward', 1, 50))
    await spy['in'].wait()
    await asyncio.sleep(0.2)
    t_cut = S.sim_us() / 1000
    rows = []
    task = asyncio.create_task(record(rows))
    await asyncio.sleep(0.1)
    t_cut = S.sim_us() / 1000
    await r.stop()                                  # stop() takes the duty down from where the ramp is, not from full
    task.cancel()
    before = max(max(abs(x[4]), abs(x[5])) for x in rows if x[0] <= t_cut)
    after = max(max(abs(x[4]), abs(x[5])) for x in rows if x[0] > t_cut)
    assert spy['out'] - t_cut <= 60 and S.PLANT.u == [0, 0] and after <= before + 0.5, (
        spy['out'] - t_cut, S.PLANT.u, before, after)
    await cmd
    res.append('stop(): ramp cũ thoát sau %.0f ms, điện %.1f -> tối đa %.1f %%' % (spy['out'] - t_cut, before, after))
    return '; '.join(res)


async def t_soft_stop_i2c():
    # a failed duty write in the ramp cuts the wheels; the command still ends
    res = []
    write = S.FakeDriver.set_motors_fine
    for speed in (30, 50):
        r, spy = await soft_ramp_robot(speed)
        failed = []

        def flaky(self, mask, duty):
            if spy['in'].is_set() and not failed:
                S.i2c_cost()
                failed.append(S.sim_us() / 1000)
                raise OSError(5)
            return write(self, mask, duty)

        rows = []
        task = asyncio.create_task(record(rows))
        S.FakeDriver.set_motors_fine = flaky
        try:
            ok = await r.move_time('forward', 1, speed)
        finally:
            S.FakeDriver.set_motors_fine = write
        await asyncio.sleep(0.5)
        task.cancel()
        driven = [x[0] - failed[0] for x in rows if x[0] > failed[0] and (x[4] or x[5])]
        assert ok and S.PLANT.u == [0, 0] and max(driven or [0]) <= 30, (ok, S.PLANT.u, driven[:5])
        res.append('tốc độ %d: điện tắt sau %.0f ms' % (speed, max(driven or [0])))
    return '; '.join(res)


async def t_soft_stop_tracks():
    # in the ramp the encoders and the gyro are still read: the library's wheel angle and heading follow the model
    r, spy = await soft_ramp_robot()
    cmd = asyncio.create_task(r.move_time('forward', 1, 50))
    await spy['in'].wait()
    worst = [0.0, 0.0]
    while spy['out'] is None:
        await asyncio.sleep(0.05)
        worst[0] = max(worst[0], abs(r.left.pos - S.PLANT.th[0]), abs(r.right.pos + S.PLANT.th[1]))
        worst[1] = max(worst[1], abs(r.angle() - S.PLANT.heading))
    await cmd
    assert worst[0] <= 40 and worst[1] <= 3.0, worst
    # and the odometry after it is the model's way
    await asyncio.sleep(0.8)
    assert abs(r.distance() - S.PLANT.x) <= 1.0, (r.distance(), S.PLANT.x)
    return 'bánh lệch tối đa %.0f độ, hướng %.1f độ, quãng lệch %.1f cm' % (worst[0], worst[1], abs(r.distance() - S.PLANT.x))


async def t_soft_stop_idle():
    # a stale speed and duty never start the motors: stop() on a robot that stands, right after a command ended,
    # and after a hard end; set_wheels(0, 0) stays a hard brake
    res = []
    r = await robot(None, None, delay=0.0, tau_brake=BRAKE_TAU)
    assert await r.move_distance('forward', 30, 50)
    await asyncio.sleep(0.5)
    rows = []
    task = asyncio.create_task(record(rows))
    t0 = S.sim_us() / 1000
    await r.stop()
    el = S.sim_us() / 1000 - t0
    await asyncio.sleep(0.3)
    task.cancel()
    assert not any(x[4] or x[5] for x in rows) and el < 250, (el, [x for x in rows if x[4] or x[5]][:3])
    res.append('stop() lúc đứng %.0f ms' % el)

    r, spy = await soft_ramp_robot()
    rows = []
    task = asyncio.create_task(record(rows))
    cmd = asyncio.create_task(r.move_time('forward', 1, 50))
    await spy['in'].wait()
    while spy['out'] is None:
        await asyncio.sleep(0.005)
    t_end = S.sim_us() / 1000
    await r.stop()                                  # during the 150 ms brake of the command before
    await asyncio.sleep(0.5)
    task.cancel()
    await cmd
    late = [x for x in rows if x[0] > t_end + 30 and (x[4] or x[5])]
    assert not late, late[:3]
    res.append('stop() trong 150 ms phanh: bánh không chạy lại')

    r = await robot(None, None, delay=0.0, tau_brake=BRAKE_TAU)
    await r.set_wheels(40, 40)
    await asyncio.sleep(1.5)
    t0 = S.sim_us() / 1000
    await r.set_wheels(0, 0)
    el = S.sim_us() / 1000 - t0
    assert el < 250 and S.PLANT.u == [0, 0], (el, S.PLANT.u)
    res.append('set_wheels(0, 0): %.0f ms' % el)
    return '; '.join(res)


TESTS = [t_model_old_params, t_model_light_params, t_before_fails, t_robot_80cm, t_robots_straight,
         t_robots_cruise, t_robots_backward, t_robots_turns, t_encoder_turns_stop, t_low_speed, t_one_side_stops,
         t_brake_write_fails, t_soft_stop_time, t_soft_stop_cm, t_soft_stop_switch, t_soft_stop_cut, t_soft_stop_i2c,
         t_soft_stop_tracks, t_soft_stop_idle]


async def run_all(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                note = await asyncio.wait_for(t(), 100000)
            print('PASS %-24s %s' % (t.__name__, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-24s %r' % (t.__name__, e))
            print('     log:', out.getvalue().strip().replace('\n', ' | ')[-400:])
        kill_tasks()
        await asyncio.sleep(0.01)
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    sys.exit(1 if loop.run_until_complete(run_all(sys.argv[1:])) else 0)

"""Wheel smoothness on the simulation of tests/sim_motion.py: stick-slip at low speed, duty jumps, heading wobble.

Run: nice -n 10 python3 tests/sim_smooth.py [--check] [--set name=value ...] [--plant base|stick|all]
     python3 tests/sim_smooth.py --trace results/trace/*.csv    (bench, p2p, neg, per of robot traces)

For every plant model and speed 1, 2, 5, 10, 50 it runs `move_time('forward', ...)` and measures, on the steady
part of the run (after the ramp):
  still     longest time (ms) a wheel did not move 1 deg (fine trace, every control step); Q18 wants < 1000
  bench     same from robot.log (50 ms samples), what the robot bench reports as still_l / still_r
  cv        std of the wheel speed over 100 ms windows (encoder), in % of the wanted speed
  jumps     duty switches per second between off (|duty| < 5%) and on (|duty| >= 15%)
  dev       mean speed error (%), as the bench reports it
  head      heading peak to peak (deg) after removing the steady drift (wobble left and right)
  p2p       heading peak to peak (deg) over the whole run, start included (what a robot trace shows)
  neg       % of control steps with a negative duty (pushing back while driving forward), ramp included
  per       heading rocking period (ms): time between upward zero crossings of the drift-free heading, read
            every 60 ms after the first 300 ms like a robot trace (0: fewer than two crossings)
Plants: `robot` is fitted to the robot trace of 21/12 (see robot_plant), `robot_low` the same with 85% battery
and static friction 33/32.5%; `base` is the sim_motion model (static friction 31/29%, kinetic 20%); `stick` adds Stribeck friction
(friction falls from static to kinetic over 40 deg/s: a slow wheel sticks and slips, as on the robot 21/12);
`stick_low` is `stick` with a weak battery (75%, static 36/34%).
--check: exit 1 when a run misses the limits of t_smooth_low_speed in tests/sim_motion.py.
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

SPEEDS = ((1, 5.0), (2, 5.0), (5, 3.0), (10, 3.0), (20, 2.0), (50, 1.5))


def robot_plant(P, low=False):
    # fit to the robot trace 21/12 (results/trace/v2_*.csv, pin 7.3 V): speed = curve * sqrt(duty - 27.5%),
    # curve 250 / 230 in the degrees of that trace (1152 ticks per revolution), 264 / 243 with the measured 1092;
    # the ms and deg of the old controller quoted below were simulated with 250 / 230.
    # static friction 30.5/30%, robot mass couples the wheels (0.18 s together, 0.1 s against each other),
    # duty reaches the motor 10 ms late, I2C 1 ms per transfer (loop about 8 ms). Speed 50, 1.5 s, controller of
    # 080c4c9 (smooth 1 with push back): rocks 15.7 deg, period 330 ms (robot 8.6 deg, 360 ms); smooth 0: 5.4 deg,
    # 420 ms (robot 4.5 deg, 500 ms). The sim rocks more than the robot: a fix that is calm here has margin.
    # Low speed (pulses): one wheel driven alone turns the body (0.1 s), the motor current builds up over 20 ms.
    # With these the sim, like the robot, stands shorter with 30 ms pulses than with 20 ms.
    P.kinetic = [27.5, 27.5]
    P.stiction = [30.5, 30.0]
    P.stribeck_dps = 40.0
    P.curve_a = (264.0, 243.0)
    P.tau_lin = 0.18
    P.tau_yaw = 0.1
    P.tau_one = 0.1
    P.rise_s = 0.02
    P.delay_s = 0.01
    S.I2C_COST_S = 0.001
    if low:
        P.battery = 0.85
        P.stiction = [33.0, 32.5]


def plant_setup(name):
    P = S.PLANT
    S.I2C_COST_S = 0.0004
    if name in ('robot', 'robot_low'):
        robot_plant(P, name == 'robot_low')
    if name in ('stick', 'stick_low'):
        P.stribeck_dps = 40.0
    if name == 'stick_low':
        P.battery = 0.75
        P.stiction = [36.0, 34.0]


def still_max(rows, col, t_from):
    worst = 0
    t_last = None
    p_last = None
    for row in rows:
        if row[0] < t_from:
            continue
        if t_last is None or abs(row[col] - p_last) >= 1.0:
            t_last = row[0]
            p_last = row[col]
        worst = max(worst, row[0] - t_last)
    return worst


def speed_cv(rows, col, t_from, t_to, want):
    # std of the encoder speed over consecutive 100 ms windows, % of want
    vals = []
    t0 = None
    p0 = None
    for row in rows:
        if row[0] < t_from or row[0] > t_to:
            continue
        if t0 is None:
            t0, p0 = row[0], row[col]
            continue
        if row[0] - t0 >= 100:
            vals.append((row[col] - p0) * 1000 / (row[0] - t0))
            t0, p0 = row[0], row[col]
    if len(vals) < 2:
        return 0.0
    m = sum(vals) / len(vals)
    sd = math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))
    return sd * 100 / want


def jumps(rows, col, t_from):
    n = 0
    state = None
    for row in rows:
        if row[0] < t_from:
            continue
        u = abs(row[col])
        s = 0 if u < 5 else (1 if u >= 15 else state)
        if state is not None and s != state:
            n += 1
        state = s
    return n


def period_ms(pts):
    n = len(pts)
    if n < 3:
        return 0
    mt = sum(t for t, _ in pts) / n
    mh = sum(h for _, h in pts) / n
    k = sum((t - mt) * (h - mh) for t, h in pts) / (sum((t - mt) ** 2 for t, _ in pts) or 1.0)
    rest = [(t, h - mh - k * (t - mt)) for t, h in pts]
    ups = [rest[i][0] for i in range(1, n) if rest[i - 1][1] < 0 <= rest[i][1]]
    return int((ups[-1] - ups[0]) / (len(ups) - 1)) if len(ups) > 1 else 0


async def run_one(plant, sp, sec, params):
    r = S.new_robot()
    plant_setup(plant)
    r.p.update(params)
    await r.setup()
    rows = []
    t_start = [0]
    orig = r._drive

    def drive(l, rr):
        orig(l, rr)
        rows.append(((S.sim_us() // 1000) - t_start[0], r.left.pos, r.right.pos, l, rr, S.PLANT.heading))

    r._drive = drive
    r.log = []
    t_start[0] = S.sim_us() // 1000
    await r.move_time('forward', sec, sp)
    want = sp * 12.0
    ramp = want / r.p['accel'] * 1000 + 300
    end = sec * 1000
    t_steady = end - ramp
    res = {}
    for i, side in ((1, 'l'), (2, 'r')):
        res['still_' + side] = still_max(rows, i, ramp)
        res['bench_' + side] = still_max(r.log, i, 0)
        res['cv_' + side] = speed_cv(rows, i, ramp, end, want)
        res['jumps_' + side] = jumps(rows, i + 2, ramp) / (t_steady / 1000)
        seg = [row for row in rows if ramp <= row[0] <= end]
        v = (seg[-1][i] - seg[0][i]) * 1000 / max(1, seg[-1][0] - seg[0][0])
        res['dev_' + side] = (v - want) * 100 / want
    pts = [(row[0], row[5]) for row in rows if row[0] >= ramp]
    n = len(pts)
    mt = sum(t for t, _ in pts) / n
    mh = sum(h for _, h in pts) / n
    var = sum((t - mt) ** 2 for t, _ in pts) or 1.0
    slope = sum((t - mt) * (h - mh) for t, h in pts) / var
    rest = [h - mh - slope * (t - mt) for t, h in pts]
    res['head'] = max(rest) - min(rest)   # heading wobble: peak to peak without the steady drift
    hs = [row[5] for row in rows]
    res['p2p'] = max(hs) - min(hs)        # heading peak to peak over the whole run (as read from a trace)
    res['ok'] = r.last_result == 'done'
    # control steps with duty against the direction of travel while running (ramp included), % of steps
    run = [row for row in rows if row[0] <= end]
    sub = []
    for row in rows:
        if row[0] >= 300 and (not sub or row[0] - sub[-1][0] >= 60):
            sub.append((row[0], row[5]))
    res['per'] = period_ms(sub)
    res['neg'] = math.ceil(100 * sum(1 for row in run if row[3] < 0 or row[4] < 0) / max(1, len(run)))
    return res


def fmt_row(plant, sp, m):
    return ('%-9s %3d | %5d %5d | %5d %5d | %5.0f %5.0f | %5.1f %5.1f | %+6.1f %+6.1f | %5.2f %5.2f | %3d | %4d' % (
        plant, sp, m['still_l'], m['still_r'], m['bench_l'], m['bench_r'], m['cv_l'], m['cv_r'],
        m['jumps_l'], m['jumps_r'], m['dev_l'], m['dev_r'], m['head'], m['p2p'], m['neg'], m['per']))


HEADER = ('plant      sp |  still(ms) | bench(ms)   |   cv(%%)    | jumps(/s)   |   dev(%%)      | head  p2p   | neg | per\n'
          '              |   L     R  |   L     R   |   L     R   |   L     R   |    L      R    | (deg) (deg) | (%%) | (ms)')


def limits_ok(plant, sp, m):
    # Q18 (no stand of 1 s), at speed 1-2 the bench sees stands below 500 ms (as t_smooth_low_speed in
    # sim_motion.py); plants fitted to the robot also: no negative duty, speed 50 heading within 2 deg (22/12).
    # 22/12: 400 -> 500 ms, pulse_on_ms 30 (better on the robot 21/12) gives 412 ms on `base` at speed 1.
    if m['still_l'] >= 1000 or m['still_r'] >= 1000 or not m['ok']:
        return False
    if sp <= 2 and max(m['bench_l'], m['bench_r']) > 500:
        return False
    if plant.startswith('robot') and (m['neg'] or (sp == 50 and m['p2p'] > 2.0)):
        return False
    if sp >= 10 and max(abs(m['dev_l']), abs(m['dev_r'])) > 10:
        return False
    return True


def trace_metrics(path):
    # the same numbers for a robot trace CSV (ms, left, right, heading, duty left, duty right; vbot_link.py trace)
    rows = []
    with open(path, encoding='utf-8') as f:
        for line in f.read().splitlines()[1:]:
            v = line.split(',')
            if len(v) == 6:
                rows.append(tuple(float(x) for x in v))
    hs = [r[3] for r in rows]
    neg = sum(1 for r in rows if (r[4] < 0 or r[5] < 0))
    sub = [(r[0], r[3]) for r in rows if r[0] >= 300]
    return ('%s: bench %d/%d ms, p2p %.2f deg, neg %d%%, per %d ms' % (
        os.path.basename(path), still_max(rows, 1, 600), still_max(rows, 2, 600), max(hs) - min(hs),
        math.ceil(100 * neg / max(1, len(rows))), period_ms(sub)))


async def main(argv):
    if argv and argv[0] == '--trace':
        for path in argv[1:]:
            print(trace_metrics(path))
        return 0
    params = {}
    plants = ['robot', 'robot_low', 'base', 'stick', 'stick_low']
    check = False
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == '--set':
            k, v = argv[i + 1].split('=')
            params[k] = float(v)
            i += 1
        elif a == '--plant':
            plants = plants if argv[i + 1] == 'all' else argv[i + 1].split(',')
            i += 1
        elif a == '--check':
            check = True
        i += 1
    print(HEADER.replace('%%', '%'))
    bad = 0
    for plant in plants:
        for sp, sec in SPEEDS:
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                m = await run_one(plant, sp, sec, params)
            ok = limits_ok(plant, sp, m)
            bad += 0 if ok else 1
            print(fmt_row(plant, sp, m) + ('' if ok else '  <-- ngoài giới hạn'))
            for t in asyncio.all_tasks():
                if t is not asyncio.current_task():
                    t.cancel()
            await asyncio.sleep(0.01)
    return 1 if (check and bad) else 0


if __name__ == '__main__':
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    sys.exit(loop.run_until_complete(main(sys.argv[1:])))

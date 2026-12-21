"""Wheel smoothness on the simulation of tests/sim_motion.py: stick-slip at low speed, duty jumps, heading wobble.

Run: nice -n 10 python3 tests/sim_smooth.py [--check] [--set name=value ...] [--plant base|stick|all]

For every plant model and speed 1, 2, 5, 10, 50 it runs `move_time('forward', ...)` and measures, on the steady
part of the run (after the ramp):
  still     longest time (ms) a wheel did not move 1 deg (fine trace, every control step); Q18 wants < 1000
  bench     same from robot.log (50 ms samples), what the robot bench reports as still_l / still_r
  cv        std of the wheel speed over 100 ms windows (encoder), in % of the wanted speed
  jumps     duty switches per second between off (|duty| < 5%) and on (|duty| >= 15%)
  dev       mean speed error (%), as the bench reports it
  head      heading peak to peak (deg) after removing the steady drift (wobble left and right)
Plants: `base` is the sim_motion model (static friction 31/29%, kinetic 20%); `stick` adds Stribeck friction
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

SPEEDS = ((1, 5.0), (2, 5.0), (5, 3.0), (10, 3.0), (50, 1.5))


def plant_setup(name):
    P = S.PLANT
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
    res['ok'] = r.last_result == 'done'
    return res


def fmt_row(plant, sp, m):
    return ('%-9s %3d | %5d %5d | %5d %5d | %5.0f %5.0f | %5.1f %5.1f | %+6.1f %+6.1f | %5.2f' % (
        plant, sp, m['still_l'], m['still_r'], m['bench_l'], m['bench_r'], m['cv_l'], m['cv_r'],
        m['jumps_l'], m['jumps_r'], m['dev_l'], m['dev_r'], m['head']))


HEADER = ('plant      sp |  still(ms) | bench(ms)   |   cv(%%)    | jumps(/s)   |   dev(%%)      | head\n'
          '              |   L     R  |   L     R   |   L     R   |   L     R   |    L      R    | (deg)')


def limits_ok(plant, sp, m):
    # same limits as t_smooth_low_speed in sim_motion.py
    if m['still_l'] >= 1000 or m['still_r'] >= 1000 or not m['ok']:
        return False
    if sp <= 2 and max(m['bench_l'], m['bench_r']) > 400:
        return False
    if sp >= 10 and max(abs(m['dev_l']), abs(m['dev_r'])) > 10:
        return False
    return True


async def main(argv):
    params = {}
    plants = ['base', 'stick', 'stick_low']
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

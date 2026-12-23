"""Thử ba ứng viên của docs/research/encoder-gyro-control.md trên mô phỏng tests/sim_motion.py.

Chạy (từ gốc repo): nice -n 10 python3 docs/research/scripts/mo_phong.py end|volt|gyro
Không sửa vbot.py: biến thể được dựng bằng cách thay một dòng trong bản nạp ở bộ nhớ hay bọc hàm.
Mô phỏng không có trượt bánh khi đi thẳng, nên không chứng minh được gì về quãng thật trên sàn.
"""
import asyncio
import contextlib
import io
import math
import os
import random
import statistics as st
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, ROOT)
sys.dont_write_bytecode = True
import sim_motion as S  # noqa: E402
import sim_smooth as SM  # noqa: E402

CM = math.pi * 6.5 / 360        # cm per wheel degree
SEEDS = range(8)
V_NOM = 7.3                     # robot plant was fitted at this battery voltage (21/12 trace)

RAMP_OLD = "v = min(vmax, v + p['accel'] * dt)\n                if lag"
RAMP_NEW = ("v = min(vmax, v + p['accel'] * dt)\n"
            "                    if duration_ms is not None and p.get('tail'):\n"
            "                        v = min(v, max(p['v_min'], p['decel'] * (duration_ms - el) / 1000))\n"
            "                if lag")


def patch_tail():
    # variant "ramp down before a timed command ends": replace one line of _run_wheels in memory
    src = open(os.path.join(ROOT, 'vbot.py'), encoding='utf-8').read()
    assert RAMP_OLD in src, 'vbot.py changed: update RAMP_OLD'
    src = src.replace(RAMP_OLD, RAMP_NEW)
    mod = types.ModuleType('vbot_tail')
    exec(compile(src, 'vbot_tail', 'exec'), mod.__dict__)
    return mod


def vary(P, seed):
    # plant uncertainty: friction +-1.5 %, motor curve +-8 %, body response +-30 %, gyro noise by seed
    rnd = random.Random(seed)
    random.seed(1000 + seed)
    d = rnd.uniform(-1.5, 1.5)
    P.stiction = [s + d + rnd.uniform(-0.5, 0.5) for s in P.stiction]
    P.kinetic = [k + d for k in P.kinetic]
    if P.curve_a:
        P.curve_a = tuple(a * rnd.uniform(0.92, 1.08) for a in P.curve_a)
    P.tau_lin *= rnd.uniform(0.7, 1.3)
    P.tau_yaw *= rnd.uniform(0.7, 1.3)


def quiet():
    return contextlib.redirect_stdout(io.StringIO())


async def fresh(seed, plant, mod=None):
    r = S.new_robot()
    if mod is not None:
        r = mod.VisionBot()
    SM.plant_setup(plant)
    vary(S.PLANT, seed)
    with quiet():
        await r.setup()
    return r


async def kill_tasks():
    for t in asyncio.all_tasks():
        if t is not asyncio.current_task():
            t.cancel()
    await asyncio.sleep(0.01)


def record(r):
    rows = []
    orig = r._drive

    def drive(l, rr):
        orig(l, rr)
        rows.append((S.sim_us() / 1000, r.left.pos, r.right.pos, l, rr))
    r._drive = drive
    return rows


def peak_decel(trace):
    # cm/s^2, from the true wheel distance sampled every 2 ms, speed over 30 ms windows
    v = [(trace[i][0], (trace[i][1] - trace[i - 15][1]) / ((trace[i][0] - trace[i - 15][0]) or 1e-9))
         for i in range(15, len(trace))]
    a = [(v[i][1] - v[i - 15][1]) / (v[i][0] - v[i - 15][0]) for i in range(15, len(v))]
    return -min(a), max(a)


async def sampler(out):
    while True:
        S.PLANT.step()
        out.append((S.sim_us() / 1e6, S.PLANT.distance()))
        await asyncio.sleep(0.002)


async def end_run(seed, variant, cmd, speed):
    mod = patch_tail() if variant == 'tail' else None
    r = await fresh(seed, 'robot', mod)
    if variant == 'tail':
        r.p['tail'] = 1
    if variant.startswith('decel'):
        r.p['decel'] = float(variant[5:])
        r.p['accel'] = float(variant[5:])
    if variant == 'noback':
        # no push back once a straight command has reached its target (speed reference 0, wheel ahead)
        orig_out = r._wheel_out

        def wheel_out(w, v, dt):
            u = orig_out(w, v, dt)
            if v == 0 and u * (1 if w.pos > w.prog_start else -1) < 0:
                return 0
            return u
        r._wheel_out = wheel_out
        r.left.prog_start, r.right.prog_start = r.left.pos, r.right.pos
    md = r._md
    if variant == 'coast':
        md.brake = lambda mask=63: md.stop(mask)
    at_brake = []
    orig_finish = r._finish

    async def finish(gen, why):
        a = S.PLANT.distance()
        await asyncio.sleep(0.05)
        at_brake.append((S.PLANT.distance() - a) / 0.05)    # speed over the first 50 ms of the stop
        await orig_finish(gen, why)
    r._finish = finish
    trace = []
    task = asyncio.create_task(sampler(trace))
    start = S.PLANT.distance()
    t0 = S.sim_us()
    with quiet():
        if cmd == 'fwd':
            await r.move_distance('forward', 30, speed)
        else:
            await r.move_time('forward', 1.5, speed)
    ms = (S.sim_us() - t0) / 1000
    await asyncio.sleep(0.4)
    task.cancel()
    d = S.PLANT.distance() - start
    back = max(x[1] for x in trace) - trace[-1][1]
    dec, acc = peak_decel(trace)
    await kill_tasks()
    return d, ms, at_brake[0], dec, acc, back


async def part_end():
    print('lệnh sp biến thể  | quãng bánh cm (tb, min..max) | ms  | tốc độ lúc dừng cm/s | giảm tốc đỉnh cm/s2 | tăng tốc đỉnh cm/s2 | bánh lùi lại cuối lệnh cm')
    for cmd in ('fwd', 'time'):
        for speed in (10, 50):
            variants = ['nay', 'noback', 'coast', 'decel600'] if cmd == 'fwd' else ['nay', 'coast', 'tail']
            for v in variants:
                res = [await end_run(s, v, cmd, speed) for s in SEEDS]
                d = [x[0] for x in res]
                print('%-4s %3d %-9s | %6.2f (%5.2f..%5.2f) | %4.0f | %5.1f | %6.0f | %6.0f | %4.2f' % (
                    cmd, speed, v, st.mean(d), min(d), max(d), st.mean(x[1] for x in res),
                    st.mean(x[2] for x in res), st.mean(x[3] for x in res), st.mean(x[4] for x in res),
                    st.mean(x[5] for x in res)))


def apply_battery(volt):
    # physical model: the motor sees duty x battery voltage, so friction thresholds move with the battery too
    P = S.PLANT
    k = volt / V_NOM
    orig = P._integrate

    def integrate(dt):
        keep = list(P.u)
        orig_pending = P.pending
        while P.pending and P.pending[0][0] <= P.t:
            _, i, speed = P.pending.pop(0)
            P.u[i] = speed
            keep[i] = speed
        P.u = [x * k for x in keep]
        P.pending = []
        orig(dt)
        P.u = keep
        P.pending = orig_pending
    P._integrate = integrate


def compensate(r, volt):
    k = V_NOM / volt
    orig = r._drive

    def drive(l, rr):
        orig(max(-100, min(100, l * k)), max(-100, min(100, rr * k)))
    r._drive = drive


async def volt_run(seed, volt, comp, test):
    r = await fresh(seed, 'robot')
    apply_battery(volt)
    if comp:
        compensate(r, volt)
    P = S.PLANT
    rows = record(r)
    start = P.distance()
    t0 = S.sim_us()
    out = {}
    with quiet():
        if test == 'fwd':
            ok = await r.move_distance('forward', 30, 50)
        elif test == 'slow':
            ok = await r.move_time('forward', 5, 1)
        elif test == 'fast':
            ok = await r.move_time('forward', 2, 100)
        else:
            ok = True
            h0 = P.heading
            errs = []
            for _ in range(4):
                h = P.heading
                ok = await r.turn_angle('right', 90, 50) and ok
                await asyncio.sleep(0.3)
                errs.append(P.heading - h - 90)
    out['ms'] = (S.sim_us() - t0) / 1000
    out['ok'] = ok
    if test == 'fwd':
        out['d'] = P.distance() - start
    if test == 'slow':
        out['d'] = P.distance() - start
        fine = [(row[0] - rows[0][0], row[1], row[2]) for row in rows]
        out['still'] = max(SM.still_max(fine, 1, 500), SM.still_max(fine, 2, 500))
    if test == 'fast':
        seg = [row for row in rows if row[0] - rows[0][0] >= 1300]
        out['v'] = (seg[-1][1] - seg[0][1]) * 1000 / (seg[-1][0] - seg[0][0])
    if test == 'turn':
        out['err'] = max(abs(e) for e in errs)
        out['ms'] = out['ms'] / 4
    await kill_tasks()
    return out


async def part_volt():
    print('pin V bù | đi 30 cm: cm, ms | tốc độ 1: cm/5 s, đứng lâu nhất ms | tốc độ 100: độ/s | quay 90 x4: sai lớn nhất, ms/lần | hỏng')
    for volt in (6.6, 7.3, 8.4):
        for comp in (False, True):
            if volt == V_NOM and comp:
                continue
            R = {t: [await volt_run(s, volt, comp, t) for s in SEEDS] for t in ('fwd', 'slow', 'fast', 'turn')}
            bad = sum(1 for t in R for x in R[t] if not x['ok'])
            m = lambda t, k: st.mean(x[k] for x in R[t])
            print('%.1f %-3s | %5.2f %5.0f | %4.2f %4.0f | %5.0f | %4.2f %5.0f | %d' % (
                volt, 'có' if comp else '-', m('fwd', 'd'), m('fwd', 'ms'), m('slow', 'd'),
                max(x['still'] for x in R['slow']), m('fast', 'v'), max(x['err'] for x in R['turn']),
                m('turn', 'ms'), bad))


async def calib_run(seed, true_scale, turns, dps):
    # hand calibration: the program is idle, the student turns the robot `turns` full turns by hand and
    # stops it against the start line (error of that alignment +-1 deg)
    rnd = random.Random(seed)
    r = await fresh(seed, 'base')
    P = S.PLANT
    await asyncio.sleep(2)
    r.reset_distance_angle()
    P.bias += rnd.uniform(-0.05, 0.05) * S.LSB     # gyro bias drift since setup (deg/s)
    total = 360.0 * turns + rnd.gauss(0, 1.0)
    turned = 0.0
    while turned < total - 0.05:
        rate = min(dps * (1 + 0.3 * math.sin(turned / 57.3)), max(3.0, (total - turned) / 0.02))
        P.rot = rate / true_scale      # the gyro reports rate / true_scale: scale error of the chip
        t0 = S.sim_us()
        await asyncio.sleep(min(0.005, (total - turned) / rate))
        turned += rate * (S.sim_us() - t0) / 1e6
    P.rot = 0.0
    await asyncio.sleep(0.5)
    scale = 360.0 * turns / r.angle()
    await kill_tasks()
    return scale


async def part_gyro():
    # the fake motor model also drives P.rot, so keep the plant from integrating its own rotation
    S.Plant._integrate = lambda self, dt: None
    print('tỉ lệ thật 1.0084 | vòng, độ/s | scale đo được: tb, sai lớn nhất (%)')
    for turns in (2, 5, 10):
        for dps in (20, 120):
            v = [await calib_run(s, 1.0084, turns, dps) for s in range(16)]
            print('%2d vòng %3d | %.4f  %.2f%%' % (turns, dps, st.mean(v), max(abs(x / 1.0084 - 1) for x in v) * 100))


if __name__ == '__main__':
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete({'end': part_end, 'volt': part_volt, 'gyro': part_gyro}[sys.argv[1]]())

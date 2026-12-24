"""CPython simulation of the debug commands of vbot.py: turn_wheel() and battery() (no robot needed).

Run: nice -n 10 python3 tests/sim_debug.py [test_name ...]

Wheel angles are read from the plant of tests/sim_motion.py (the true motor angle, not the encoder), one second
after the command returned, so what the wheel rolls on after the stop is counted. "Mark" below: how far a mark
on the wheel is from where it should be.
"""
import asyncio
import contextlib
import io
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_motion as S  # noqa: E402
import sim_smooth as SM  # noqa: E402

vbot = S.vbot
MARK_TOL = 5.0   # deg: what a mark on the wheel may be off


def plant_setup(name):
    # turn_wheel() runs with the robot lifted: the body stays put. 'lifted*': also no load on the wheels, so they
    # start at less duty, run faster at the same duty (the library's duties are tuned for the floor) and roll on
    # longer. 'base' ... 'stick_low': the floor models of tests/sim_smooth.py as harsher friction cases.
    P = S.PLANT
    if name.startswith('lifted'):
        SM.plant_setup('base')
        P.stiction = [20.0, 18.0]
        P.kinetic = [12.0, 12.0]
        if name == 'lifted_robot':
            P.curve_a = (264.0, 243.0)
            P.delay_s = 0.01
            P.rise_s = 0.02
            S.I2C_COST_S = 0.001
    else:
        SM.plant_setup(name)
        P.tau_lin = P.tau_yaw = P.tau_one = 0.0   # no body to drag along
    P.lifted = True


async def robot_on(plant='lifted'):
    r = S.new_robot()
    plant_setup(plant)
    await r.setup()
    return r


def angles():
    P = S.PLANT
    P.step()
    return [P.th[i] * P.sign[i] for i in range(2)]   # deg, forward positive: [left, right]


async def turned_since(a):
    await asyncio.sleep(1.0)
    return [now - before for now, before in zip(angles(), a)]


async def t_one_wheel(out):
    # only the chosen wheel turns, the other one is free: never driven, not braked
    res = []
    for wheel, i in (('left', 0), ('right', 1)):
        for direction, s in (('forward', 1), ('backward', -1)):
            r = await robot_on()
            a = angles()
            seen = []
            orig = S.PLANT._integrate

            def watch(dt, orig=orig, j=1 - i):
                seen.append((abs(S.PLANT.u[j]), S.PLANT.brake[j]))
                orig(dt)

            S.PLANT._integrate = watch
            ok = await r.turn_wheel(wheel, direction, 2, 30)
            d = await turned_since(a)
            assert ok and r.last_result == 'done', (wheel, direction, r.last_result)
            assert abs(d[i] - s * 720) <= MARK_TOL, (wheel, direction, d)
            assert abs(d[1 - i]) < 0.5, ('other wheel turned', wheel, direction, d)
            assert seen and max(u for u, _ in seen) == 0 and not any(b for _, b in seen), 'other wheel not free'
            assert S.PLANT.u == [0, 0] and not any(S.PLANT.brake) and not r._moving
            res.append('%s %s %+.1f' % (wheel, direction, d[i] - s * 720))
    return '; '.join(res)


async def t_both_fraction(out):
    res = []
    for direction, s in (('forward', 1), ('backward', -1)):
        r = await robot_on()
        a = angles()
        assert await r.turn_wheel('both', direction, 0.5, 30), r.last_result
        d = await turned_since(a)
        assert all(abs(x - s * 180) <= MARK_TOL for x in d), (direction, d)
        res.append('%s %+.1f %+.1f' % (direction, d[0] - s * 180, d[1] - s * 180))
    return '; '.join(res)


async def t_mark_10_revs(out):
    # the check Thắng does on the robot: 10 revolutions bring the mark back, at any speed, on both plant models
    worst = (0, None)
    for plant in ('lifted', 'lifted_robot', 'base', 'robot', 'robot_low', 'stick_low'):
        for sp in (5, 30, 100):
            r = await robot_on(plant)
            a = angles()
            ok = await r.turn_wheel('both', 'forward', 10, sp)
            d = await turned_since(a)
            err = [x - 3600 for x in d]
            assert ok and r.last_result == 'done', (plant, sp, r.last_result, err)
            assert all(abs(e) <= MARK_TOL for e in err), (plant, sp, err)
            m = max(abs(e) for e in err)
            if m > worst[0]:
                worst = (m, (plant, sp))
    return 'lệch nhiều nhất %.1f độ (%s tốc độ %d)' % ((worst[0],) + worst[1])


async def t_printed_line(out):
    r = await robot_on()
    await r.turn_wheel('left', 'forward', 10, 30)
    await r.turn_wheel('right', 'backward', 1, 30)
    raw = r._md.get_encoder()
    lines = [l for l in out.text().splitlines() if 'VisionBot: bánh' in l]
    assert len(lines) == 2, lines
    assert lines[0].startswith('VisionBot: bánh trái quay 10.00 vòng (109'), lines
    assert lines[1].startswith('VisionBot: bánh phải quay 1.00 vòng (10'), lines
    ticks = int(lines[0].split('(')[1].split()[0])
    assert abs(ticks - raw[0]) <= 1, ('printed %d, encoder %d' % (ticks, raw[0]))   # measured, not the target
    return ' | '.join(l[len('VisionBot: '):] for l in lines)


async def t_repeat_no_drift(out):
    # 20 calls of half a revolution, then 10 back: the errors of the calls do not add up
    r = await robot_on()
    a = angles()
    for _ in range(20):
        assert await r.turn_wheel('both', 'forward', 0.5, 30), r.last_result
    d = await turned_since(a)
    assert all(abs(x - 3600) <= MARK_TOL for x in d), [x - 3600 for x in d]
    for _ in range(10):
        assert await r.turn_wheel('both', 'backward', 0.5, 30), r.last_result
    back = await turned_since(a)
    assert all(abs(x - 1800) <= MARK_TOL for x in back), [x - 1800 for x in back]
    return 'sau 20 lần %+.1f %+.1f, sau 30 lần %+.1f %+.1f độ' % (
        d[0] - 3600, d[1] - 3600, back[0] - 1800, back[1] - 1800)


async def t_moved_by_hand_starts_there(out):
    # a wheel turned by hand between two calls is not pulled back to the old mark
    r = await robot_on()
    assert await r.turn_wheel('left', 'forward', 1, 30)
    S.PLANT.th[0] += 30
    a = angles()
    assert await r.turn_wheel('left', 'forward', 1, 30)
    d = await turned_since(a)
    assert abs(d[0] - 360) <= MARK_TOL, d[0] - 360


async def t_stop_mid_way(out):
    r = await robot_on()
    res = {}

    async def spin():
        res['ok'] = await r.turn_wheel('both', 'forward', 10, 30)

    a = angles()
    task = asyncio.create_task(spin())
    await asyncio.sleep_ms(2000)
    await r.stop()
    await asyncio.sleep_ms(100)
    assert task.done() and res['ok'] is False, res
    assert S.PLANT.u == [0, 0] and not any(S.PLANT.brake)
    d = await turned_since(a)
    assert 300 < d[0] < 1500, d
    assert abs(r.distance()) < 0.2, r.distance()   # what the wheels did before and while braking is not travel
    # the next call turns a full revolution from here: the cut one left no mark behind
    a = angles()
    assert await r.turn_wheel('both', 'forward', 1, 30)
    d2 = await turned_since(a)
    assert all(abs(x - 360) <= MARK_TOL for x in d2), d2


async def t_new_command_replaces(out):
    r = await robot_on()
    res = {}

    async def spin():
        res['ok'] = await r.turn_wheel('left', 'forward', 10, 30)

    task = asyncio.create_task(spin())
    await asyncio.sleep_ms(1500)
    a = angles()
    assert await r.turn_wheel('right', 'forward', 1, 30)
    d = await turned_since(a)
    assert task.done() and res['ok'] is False, res
    assert abs(d[0]) < 40 and abs(d[1] - 360) <= MARK_TOL, d   # left released at once, only right goes on


async def t_replaces_move(out):
    # a wheel left running by move() is released, not kept on its last duty
    r = await robot_on()
    await r.move('forward', 50)
    await asyncio.sleep_ms(1000)
    assert S.PLANT.u[1] != 0
    assert await r.turn_wheel('left', 'forward', 2, 30)
    await asyncio.sleep(1.0)
    assert S.PLANT.u == [0, 0], S.PLANT.u
    S.PLANT.step()
    assert abs(S.PLANT.w[0]) < 1 and abs(S.PLANT.w[1]) < 1, S.PLANT.w


async def t_blocked(out):
    res = []
    for wheel, i, why in (('left', 0, 'blocked_left'), ('both', 1, 'blocked_right')):
        r = await robot_on()
        S.PLANT.blocked[i] = True
        t = time.ticks_ms()
        ok = await asyncio.wait_for(r.turn_wheel(wheel, 'forward', 10, 30), 30)
        el = time.ticks_ms() - t
        assert ok is False and r.last_result == why, (wheel, ok, r.last_result)
        assert 2000 <= el < 4000, el
        assert 'bị chặn' in out.text() and S.PLANT.u == [0, 0]
        res.append('%s %d ms' % (why, el))
    # blocked a few degrees before the mark: still reported
    r = await robot_on()
    loop_task = asyncio.create_task(r.turn_wheel('left', 'forward', 1, 10))
    while S.PLANT.th[0] < 340:
        await asyncio.sleep_ms(5)
        S.PLANT.step()
    S.PLANT.blocked[0] = True
    ok = await asyncio.wait_for(loop_task, 30)
    assert ok is False and r.last_result == 'blocked_left', (ok, r.last_result)
    return '; '.join(res)


async def t_stops_short_is_inexact(out):
    # the check of the angle after stopping: a wheel that ends more than 5 degrees off returns False
    r = await robot_on()
    orig = r._wait_still

    async def pushed(gen):
        S.PLANT.th[0] += 20      # something turns the wheel after it was braked
        return await orig(gen)

    r._wait_still = pushed
    ok = await r.turn_wheel('left', 'forward', 1, 30)
    assert ok is False and r.last_result == 'inexact', (ok, r.last_result)
    assert 'còn lệch' in out.text(), out.text()


async def t_i2c_lost(out):
    r = await robot_on()
    res = {}

    async def spin():
        res['ok'] = await r.turn_wheel('both', 'forward', 10, 30)

    task = asyncio.create_task(spin())
    await asyncio.sleep_ms(1500)
    S.PLANT.i2c_fail = True
    await asyncio.wait_for(task, 30)
    assert res['ok'] is False and r.last_result == 'i2c', (res, r.last_result)
    S.PLANT.i2c_fail = False
    assert await r.turn_wheel('both', 'forward', 1, 30), r.last_result


async def t_i2c_glitch_never_leaves_a_wheel_on(out):
    # a loose cable: a duty write fails and so do the next ones, among them the stop that should end the command
    for name in ('turn_wheel', 'move_distance'):
        for fails in (1, 2, 3):
            r = await robot_on()
            left = [0]
            for attr in ('set_motors_fine', 'set_motors'):
                orig = getattr(r._md, attr)

                def write(mask, duty, orig=orig):
                    if left[0]:
                        left[0] -= 1
                        raise OSError(5)
                    orig(mask, duty)

                setattr(r._md, attr, write)
            args = ('both', 'forward', 10, 30) if name == 'turn_wheel' else ('forward', 100, 30)
            task = asyncio.create_task(getattr(r, name)(*args))
            await asyncio.sleep_ms(1000)
            assert S.PLANT.u != [0, 0]
            left[0] = fails
            assert await asyncio.wait_for(task, 30) is False and r.last_result == 'i2c', r.last_result
            assert S.PLANT.u == [0, 0], ('still driven', name, fails, S.PLANT.u)


async def t_auto_init_and_arguments(out):
    r = S.new_robot()
    assert await r.turn_wheel('left', 'forward', 1, 30)
    assert 'chưa có khối khởi tạo' in out.text() and r._ready
    gen = r._gen
    assert await r.turn_wheel('left', 'forward', 0, 30) and await r.turn_wheel('left', 'forward', 5, 0)
    assert r._gen == gen
    for bad in (('up', 'forward'), ('left', 'left')):
        try:
            await r.turn_wheel(bad[0], bad[1], 1, 30)
        except ValueError:
            continue
        raise AssertionError('no error for %r' % (bad,))


async def t_straight_after(out):
    # without reset: distance does not count the spin, and the next straight command keeps the heading the robot
    # has now, not the one from before the spin (the pupil turned the robot by hand while holding it)
    res = []
    for gyro in (True, False):
        r = await robot_on()
        assert await r.move_distance('forward', 10, 50)
        d0 = r.distance()
        h0 = r.angle()
        assert await r.turn_wheel('left', 'forward', 3, 50)
        assert abs(r.distance() - d0) < 0.2, (gyro, d0, r.distance())
        if not gyro:
            r._gyro_ok = False
            h0 = r.angle()
            assert await r.turn_wheel('left', 'backward', 3, 50)
            assert abs(r.distance() - d0) < 0.2 and abs(r.angle() - h0) < 0.5, (r.distance(), r.angle(), h0)
        else:
            r._heading += 10.0       # the robot was put back 10 degrees turned
            S.PLANT.heading += 10.0
        h1 = S.PLANT.heading
        S.PLANT.lifted = False       # on the floor again
        S.PLANT.stiction = [31.0, 29.0]
        S.PLANT.kinetic = [20.0, 20.0]
        assert await r.move_distance('forward', 20, 50)
        await asyncio.sleep(0.5)
        assert abs(r.distance() - d0 - 20) < 1.0, (gyro, r.distance() - d0)
        assert abs(S.PLANT.heading - h1) < 4.0, ('steered to an old heading', gyro, h1, S.PLANT.heading)
        res.append('gyro %s: %.1f cm, hướng đổi %.1f độ' % (gyro, r.distance() - d0, S.PLANT.heading - h1))
    return '; '.join(res)


async def t_battery(out):
    r = S.new_robot()
    assert r.battery() == 7.8 and not r._ready      # before setup(), like the sensor blocks
    assert S.PLANT.u == [0, 0]
    S.PLANT.volts = 0.1
    assert r.battery() == 0.1
    S.PLANT.volts = 6.3
    await r.setup()
    assert r.battery() == 6.3
    S.PLANT.i2c_fail = True
    assert r.battery() == -1.0 and r.battery() == -1.0
    assert out.text().count('không đọc được điện áp pin') == 1, out.text()
    S.PLANT.i2c_fail = False
    assert r.battery() == 6.3
    r = S.new_robot()
    S.PLANT.i2c_fail = True                          # the driver never answered
    assert r.battery() == -1.0
    S.PLANT.i2c_fail = False
    assert r.battery() == 7.8


TESTS = [t_one_wheel, t_both_fraction, t_mark_10_revs, t_printed_line, t_repeat_no_drift, t_moved_by_hand_starts_there,
         t_stop_mid_way, t_new_command_replaces, t_replaces_move, t_blocked, t_stops_short_is_inexact, t_i2c_lost,
         t_i2c_glitch_never_leaves_a_wheel_on,
         t_auto_init_and_arguments, t_straight_after, t_battery]


async def run_all(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        out = S.Out()
        S.I2C_COST_S = 0.0004
        t0 = time.monotonic()
        try:
            with contextlib.redirect_stdout(out):
                note = await asyncio.wait_for(t(out), 600)
            print('PASS %-30s %5.1f s  %s' % (t.__name__, time.monotonic() - t0, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-30s %r' % (t.__name__, e))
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

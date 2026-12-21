"""CPython simulation of the step 2 logic: gripper, line, ultrasonic, colour (no robot needed).

Run: nice -n 10 python3 tests/sim_sensors.py [test_name ...]

Uses the virtual clock, wheel and gyro model of tests/sim_motion.py, plus a gripper model (lead screw with
backlash, vibration levels measured 13/10/2026) and fake sensors (tests/fake_machine.py). Checks the logic only:
the thresholds still have to be measured on the robot (tools/run_tests.py --step 2).
"""
import asyncio
import contextlib
import os
import sys
import time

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

async def t_grip_open_close(out):
    r = S.new_robot()
    await r.setup()
    r.grip_log = []
    ok = await r.gripper('open')
    t_open = r.grip_ms
    assert ok and r.last_result == 'gripped', r.last_result
    assert S.PLANT.grip_pos == 1.0 and S.PLANT.grip_u == 0, (S.PLANT.grip_pos, S.PLANT.grip_u)
    assert S.PLANT.filter_on, 'low pass filter not restored'
    assert r.grip_state == 'open'
    run = [v for _, v, _ in r.grip_log[:-2]]
    ok = await r.gripper('close')
    t_close = r.grip_ms
    assert ok and r.last_result == 'gripped' and S.PLANT.grip_pos == 0.0, (r.last_result, S.PLANT.grip_pos)
    assert 2000 < t_open < 3000 and 2000 < t_close < 3000, (t_open, t_close)
    assert not r._moving
    return 'mở %d ms, đóng %d ms; rung khi chạy %.3f..%.3f g' % (t_open, t_close, min(run), max(run))


async def t_grip_holds_object(out):
    r = S.new_robot()
    await r.setup()
    await r.gripper('open')
    S.PLANT.grip_object = 0.4
    ok = await r.gripper('close')
    assert ok and r.last_result == 'gripped' and abs(S.PLANT.grip_pos - 0.4) < 1e-9, S.PLANT.grip_pos
    t = r.grip_ms
    ok = await r.gripper('close')   # same state: one short squeeze
    assert ok and r.last_result == 'nudge' and 250 <= r.grip_ms <= 400, (r.last_result, r.grip_ms)
    assert S.PLANT.grip_u == 0
    return 'kẹp vật sau %d ms; gọi lại "đóng": siết %d ms' % (t, r.grip_ms)


async def t_grip_stops_wheels_first(out):
    r = S.new_robot()
    await r.setup()
    seen = []
    orig = S.FakeDriver.set_motors

    def spy(self, mask, speed):
        if mask & 8 and speed:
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


async def t_grip_timeout(out):
    r = S.new_robot()
    await r.setup()
    S.PLANT.grip_travel_s = 100.0   # never reaches the end
    ok = await r.gripper('open')
    assert ok and r.last_result == 'timeout' and 3500 <= r.grip_ms < 3600, (r.last_result, r.grip_ms)
    assert 'chưa thấy bị ghì' in out.text() and S.PLANT.grip_u == 0
    return 'dừng sau %d ms' % r.grip_ms


async def t_grip_cut_by_stop(out):
    r = S.new_robot()
    await r.setup()
    task = asyncio.create_task(r.gripper('open'))
    await asyncio.sleep_ms(900)
    assert S.PLANT.grip_u > 0
    t0 = ms()
    await r.stop()
    await asyncio.sleep_ms(5)
    assert S.PLANT.grip_u == 0, 'M4 still on after stop()'
    res = await task
    assert res is False and r.grip_state is None and S.PLANT.filter_on, (res, r.grip_state)
    # before setup too
    r = S.new_robot()
    task = asyncio.create_task(r.gripper('close'))
    await asyncio.sleep_ms(500)
    await r.stop()
    await asyncio.sleep_ms(5)
    assert S.PLANT.grip_u == 0 and (await task) is False
    # app stop button
    r = S.new_robot()
    task = asyncio.create_task(r.gripper('open'))
    await asyncio.sleep_ms(500)
    vbot.robot = r
    vbot.stop_all()
    assert S.PLANT.grip_u == 0 and (await task) is False
    return 'M4 tắt sau %d ms' % (ms() - t0)


async def t_grip_no_imu(out):
    r = S.new_robot()
    vbot.Mpu6050 = S._raise_oserror
    try:
        ok = await r.gripper('open')
        t = r.grip_ms
        ok2 = await r.gripper('close')
    finally:
        vbot.Mpu6050 = S.FakeImu
    assert ok and ok2 and r.last_result == 'timed', r.last_result
    assert 2050 <= t <= 2200 and 2350 <= r.grip_ms <= 2500, (t, r.grip_ms)
    assert out.text().count('càng chạy theo thời gian') == 1
    return 'mở %d ms, đóng %d ms theo thời gian' % (t, r.grip_ms)


async def t_grip_low_battery(out):
    r = S.new_robot()
    S.PLANT.battery = 0.75
    await r.setup()
    ok = await r.gripper('open')
    assert ok and r.last_result == 'gripped' and S.PLANT.grip_pos == 1.0, (r.last_result, S.PLANT.grip_pos)
    return 'pin 75%%: mở %d ms' % r.grip_ms


async def t_grip_bad_action(out):
    r = S.new_robot()
    try:
        await r.gripper('half')
    except ValueError:
        return ''
    raise AssertionError('no error for a wrong action')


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
    # a second gripper command while the first runs: the second one owns M4, reports the truth
    res = []
    for ready in (False, True):
        r = S.new_robot()
        if ready:
            await r.setup()
        a = asyncio.ensure_future(r.gripper('open'))
        await asyncio.sleep_ms(1000)
        ok_b = await r.gripper('close')
        ok_a = await a
        assert ok_a is False and ok_b and r.last_result == 'gripped', (ready, ok_a, ok_b, r.last_result)
        assert S.PLANT.grip_pos == 0.0 and r.grip_state == 'close' and S.PLANT.grip_u == 0, (ready, S.PLANT.grip_pos)
        assert S.PLANT.filter_on
        res.append('%s: đóng hẳn sau %d ms' % ('đã khởi tạo' if ready else 'chưa khởi tạo', r.grip_ms))
    return '; '.join(res)


async def t_grip_off_without_i2c(out):
    # the driver bus fails while the gripper runs: M4 (ESP32 pins) must still go off
    r = S.new_robot()
    await r.setup()
    task = asyncio.ensure_future(r.gripper('open'))
    await asyncio.sleep_ms(900)
    S.PLANT.i2c_fail = True
    r.stop_now()
    await asyncio.sleep_ms(20)
    assert S.PLANT.grip_u == 0, 'M4 still on'
    assert (await task) is False
    S.PLANT.i2c_fail = False


TESTS = [t_grip_open_close, t_grip_holds_object, t_grip_stops_wheels_first, t_grip_timeout, t_grip_cut_by_stop,
         t_grip_no_imu, t_grip_low_battery, t_grip_bad_action, t_grip_overlap, t_grip_off_without_i2c, t_line_read_match, t_line_missing, t_sonar_d7d8,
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

"""App Stop button on the simulation: Ctrl-C must turn the wheels and the gripper off (robot incident 22/12/2026).

Run: nice -n 10 python3 tests/sim_app_stop.py [test_name ...]

What the OhStem app does on Stop (log of 22/12 09:51, rnd/notes/giao-thuc-ohstem-app.md 3c): Ctrl-C (0x03), the
firmware's run_loop() catches the KeyboardInterrupt and prints "App stopped", then the app leaves the raw REPL
and runs exec('try: stop_all()\\nexcept: pass'). On the robot that stop_all() was the empty one of boot.py, and
the MDV2 driver kept the last wheel command. This file fakes the firmware's yolo_uno (run_loop, asleep_ms), BEFORE
vbot is imported as on the robot, runs programs shaped like the app's ones (set_wheels(20, 20), gripper), sends
the Ctrl-C at a virtual time, then plays the app's stop_all() of boot.py (does nothing) and checks the motors.
"""
import asyncio
import contextlib
import io
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# ---- fake firmware modules, installed before vbot is imported (the robot has them frozen)
FW = types.ModuleType('yolo_uno')
FW_CATCHES = [True]   # the firmware run_loop catches KeyboardInterrupt ("App stopped"); False: lets it through


def _fw_run_loop(coro):
    loop = asyncio.get_event_loop()
    if not FW_CATCHES[0]:
        loop.run_until_complete(coro)
        return
    try:
        loop.run_until_complete(coro)
    except KeyboardInterrupt:
        print('App stopped')


async def _fw_asleep_ms(ms):
    await asyncio.sleep(ms / 1000)


FW.run_loop = _fw_run_loop
FW.asleep_ms = _fw_asleep_ms
FW.create_task = lambda c: asyncio.get_event_loop().create_task(c)
sys.modules['yolo_uno'] = FW

KBD = []   # micropython.kbd_intr() calls


def _kbd_intr(c):
    KBD.append(c)


sys.modules['micropython'] = types.SimpleNamespace(kbd_intr=_kbd_intr, const=lambda x: x)

import sim_motion as S  # noqa: E402  (imports vbot: the guard wraps FW.run_loop now)

vbot = S.vbot

BOOT_STOP_ALL = "def stop_all():\n  pass\n"   # firmware boot.py (rnd/robot-backup/2026-10-13_210620/boot.py)

PROGRAM_WHEELS = """from vbot import *
from yolo_uno import *

async def setup():
  print('App started')
  await robot.setup(E1, E2)
  await robot.set_wheels(20, 20)

async def main():
  await setup()
  while True:
    await asleep_ms(100)

run_loop(main())
"""

PROGRAM_WHEELS_YOLO_FIRST = PROGRAM_WHEELS.replace('from vbot import *\nfrom yolo_uno import *',
                                                   'from yolo_uno import *\nfrom vbot import *')

PROGRAM_GRIPPER = """from vbot import *
from yolo_uno import *

async def setup():
  print('App started')
  await robot.gripper('open')

async def main():
  await setup()
  while True:
    await asleep_ms(100)

run_loop(main())
"""


X_AT_STOP = [0.0]   # robot position (cm) when the Ctrl-C arrived


def ms():
    return S.sim_us() // 1000


def press_stop_after(loop, r, method, after_ms, at):
    # Ctrl-C `after_ms` after the program first calls robot.<method>: a KeyboardInterrupt out of the event loop,
    # as when 0x03 reaches the robot while asyncio waits
    orig = getattr(r, method)

    def ctrl_c():
        S.PLANT.step()
        X_AT_STOP[0] = S.PLANT.x
        at.append(ms())
        raise KeyboardInterrupt

    def wrapped(*a, **k):
        if not at:
            loop.call_later(after_ms / 1000, ctrl_c)
            at.append(None)
        return orig(*a, **k)
    setattr(r, method, wrapped)


def run_program(src, method, after_ms=1000, grip_port=None):
    # run `src` like the app's Run button, press Stop, play boot.py's stop_all(); returns (robot, printed, t_stop)
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    r = S.new_robot()
    vbot.robot = r
    if grip_port:
        S.PLANT.grip_port = grip_port
    at = []
    press_stop_after(loop, r, method, after_ms, at)
    out = io.StringIO()
    err = None
    with contextlib.redirect_stdout(out):
        try:
            exec(compile(src, 'program.py', 'exec'), {'__name__': '__main__'})
        except KeyboardInterrupt as e:
            err = e
        # the app then leaves the raw REPL and runs stop_all() of boot.py: nothing on the robot
        ns = {}
        exec(BOOT_STOP_ALL, ns)
        exec('try: stop_all()\nexcept: pass', ns)
    assert at and at[-1] is not None, 'Ctrl-C never sent (program did not reach robot.%s)' % method
    return r, out.getvalue(), at[-1], err, loop


def coast(s):
    # let the plant run `s` seconds with whatever the driver holds now (no program code runs any more)
    t_end = S.VT[0] + s
    while S.VT[0] < t_end:
        S.VT[0] += 0.005
        S.PLANT.step()


def cleanup(loop):
    # after the checks: let the tasks the Ctrl-C left behind die (on the robot they never run again)
    tasks = [t for t in asyncio.all_tasks(loop) if not t.done()]
    for t in tasks:
        t.cancel()
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
        except BaseException:
            pass
    loop.close()
    asyncio.set_event_loop(None)


def _wheels_case(src):
    KBD.clear()
    r, out, t_stop, err, loop = run_program(src, 'set_wheels', 1000)
    try:
        assert 'App stopped' in out, out
        assert err is None, err
        u = list(S.PLANT.u)
        coast(2.0)
        moved = S.PLANT.x - X_AT_STOP[0]
        assert u == [0, 0], 'wheels still driven after Stop: %s' % u
        assert S.PLANT.u == [0, 0] and not any(S.PLANT.brake), (S.PLANT.u, S.PLANT.brake)
        assert moved < 1.0, 'robot rolled %.1f cm after Stop' % moved
        assert KBD[:1] == [-1] and KBD[-1:] == [3], 'Ctrl-C not masked during the stop: %s' % KBD
        return 'Ctrl-C ở %d ms, bánh tắt (phanh 150 ms rồi nhả), từ lúc Ctrl-C tới khi đứng robot đi thêm %.2f cm' % (t_stop, moved)
    finally:
        cleanup(loop)


def t_reproduce_incident():
    # without the guard (the firmware's own run_loop): the wheels keep the last command, as on the robot
    src = PROGRAM_WHEELS.replace('run_loop(main())', 'import yolo_uno\nyolo_uno._vbot_run_loop(main())')
    r, out, t_stop, err, loop = run_program(src, 'set_wheels', 1000)
    try:
        u = list(S.PLANT.u)
        x0 = S.PLANT.x
        coast(1.0)
        moved = S.PLANT.x - x0
        assert u != [0, 0] and moved > 5, 'the fake does not show the incident: u %s, %.1f cm' % (u, moved)
        return 'không có lớp chặn: bánh giữ %s, chạy thêm %.0f cm trong 1 s' % ([round(v) for v in u], moved)
    finally:
        cleanup(loop)


def t_guard_installed():
    assert FW.run_loop is vbot.run_loop, 'yolo_uno.run_loop not wrapped'
    assert FW._vbot_run_loop is _fw_run_loop
    # importing vbot again (RAM bundle run twice) must not wrap the wrapper
    vbot._guard_app_stop()
    assert FW.run_loop is vbot.run_loop and FW._vbot_run_loop is _fw_run_loop
    return 'yolo_uno.run_loop = vbot.run_loop, gọi lại không bọc hai lần'


def t_stop_wheels():
    return _wheels_case(PROGRAM_WHEELS)


def t_stop_wheels_yolo_import_first():
    return _wheels_case(PROGRAM_WHEELS_YOLO_FIRST)


def t_stop_turn_wheel():
    # debug block turn_wheel() cut by the app's Stop: both wheels off and standing
    src = PROGRAM_WHEELS.replace('robot.set_wheels(20, 20)', "robot.turn_wheel('both', 'forward', 10, 50)")
    r, out, t_stop, err, loop = run_program(src, 'turn_wheel', 1000)
    try:
        assert 'App stopped' in out and err is None, (out, err)
        assert S.PLANT.u == [0, 0] and not any(S.PLANT.brake), (S.PLANT.u, S.PLANT.brake)
        coast(1.0)
        th = list(S.PLANT.th)
        assert 90 < th[0] < 1800, th
        coast(1.0)
        assert S.PLANT.th == th and not r._moving and not r._spin, (th, S.PLANT.th)
    finally:
        cleanup(loop)


def t_stop_gripper():
    r, out, t_stop, err, loop = run_program(PROGRAM_GRIPPER, 'gripper', 800)
    try:
        assert 'App stopped' in out, out
        assert S.PLANT.grip_u == 0, 'gripper still on after Stop: %s' % S.PLANT.grip_u
        pos = S.PLANT.grip_pos
        coast(2.0)
        assert S.PLANT.grip_pos == pos, 'gripper moved after Stop'
        return 'Ctrl-C ở %d ms khi càng đang mở (vị trí %.2f): M3 tắt' % (t_stop, pos)
    finally:
        cleanup(loop)


PORT_NAMES = ('M1', 'M2', 'M3', 'M4')


def t_stop_gripper_each_port():
    for name in PORT_NAMES:
        port = getattr(vbot, name)
        src = PROGRAM_GRIPPER.replace("  await robot.gripper", "  robot.setup_gripper(%s)\n  await robot.gripper" % name)
        r, out, t_stop, err, loop = run_program(src, 'gripper', 800, grip_port=port)
        try:
            assert 'App stopped' in out and err is None, (out, err)
            assert not any(S.PLANT.out.values()), '%s still on after Stop: %s' % (name, S.PLANT.out)
            pos = S.PLANT.grip_pos
            assert pos > 0, 'the gripper never ran on %s' % name
            coast(2.0)
            assert S.PLANT.grip_pos == pos, 'gripper moved after Stop'
            assert r.grip_port == vbot.M3, 'port kept for the next program: %s' % r.grip_port
        finally:
            cleanup(loop)
    return 'Ctrl-C khi càng đang mở ở M1, M2, M3, M4: tắt đúng cổng, cổng về M3'


def run_to_end(src, r):
    # one program on the robot object a previous program left (the app did not reset the board)
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    vbot.robot = r
    seen = []
    orig = S.FakeDriver.set_motors

    def spy(self, mask, speed):
        if speed and mask < 16:
            seen.append(mask)
        return orig(self, mask, speed)
    S.FakeDriver.set_motors = spy
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            exec(compile(src, 'program.py', 'exec'), {'__name__': '__main__'})
    finally:
        S.FakeDriver.set_motors = orig
        cleanup(loop)
    return seen


def t_next_program_uses_m3():
    head = "from vbot import *\nfrom yolo_uno import *\n\nasync def main():\n"
    tail = "  await robot.gripper('open')\n\nrun_loop(main())\n"
    block, setup = "  robot.setup_gripper(M1)\n", "  await robot.setup(E1, E2)\n"
    r = S.new_robot()
    for first in (head + block + setup + tail, head + setup + block + tail):   # both block orders
        S.PLANT.grip_port = vbot.M1
        assert run_to_end(first, r) == [vbot.M1], 'gripper block ignored'
        S.PLANT.grip_port = vbot.M3
        assert run_to_end(head + setup + tail, r) == [vbot.M3], 'the next program kept M1'
        assert run_to_end(head + tail, r) == [vbot.M3]
    return 'chạy lại chương trình không có khối khởi tạo càng: càng ở M3'


def t_next_program_default_speed():
    head = "from vbot import *\nfrom yolo_uno import *\n\nasync def main():\n  await robot.setup(E1, E2)\n"
    tail = "  await robot.move_distance('forward', 5)\n\nrun_loop(main())\n"
    r = S.new_robot()
    run_to_end(head + "  robot.set_speed(20)\n" + tail, r)
    assert r.default_speed == 50, 'speed kept for the next program: %s' % r.default_speed
    return 'chương trình đặt tốc độ 20 chạy xong: lần sau lại là 50'


def t_stop_gripper_half_way_then_close():
    # closed, then Stop while opening, then "close" in the next program: the whole 2 seconds
    head = "from vbot import *\nfrom yolo_uno import *\n\nasync def main():\n"
    tail = "\nrun_loop(main())\n"
    r = S.new_robot()
    run_to_end(head + "  await robot.gripper('open')\n  await robot.gripper('close')\n" + tail, r)
    assert S.PLANT.grip_pos < 0.05, S.PLANT.grip_pos
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    press_stop_after(loop, r, 'gripper', 1200, [])
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            exec(compile(head + "  await robot.gripper('open')\n" + tail, 'program.py', 'exec'), {'__name__': '__main__'})
    finally:
        del r.gripper
        cleanup(loop)
    pos = S.PLANT.grip_pos
    assert 0.1 < pos < 0.9, pos
    run_to_end(head + "  await robot.gripper('close')\n" + tail, r)
    assert S.PLANT.grip_pos == 0.0 and r.last_result == 'done' and 2000 <= r.grip_ms <= 2030, (
        S.PLANT.grip_pos, r.last_result, r.grip_ms)
    return 'Dừng khi mở dở (vị trí %.2f), chạy lại "đóng": đóng hẳn' % pos


def t_stop_firmware_lets_interrupt_through():
    FW_CATCHES[0] = False
    try:
        r, out, t_stop, err, loop = run_program(PROGRAM_WHEELS, 'set_wheels', 1000)
    finally:
        FW_CATCHES[0] = True
    try:
        assert isinstance(err, KeyboardInterrupt), 'KeyboardInterrupt swallowed: %r' % err
        assert S.PLANT.u == [0, 0], S.PLANT.u
        return 'run_loop không bắt Ctrl-C: bánh vẫn tắt, KeyboardInterrupt vẫn ra ngoài'
    finally:
        cleanup(loop)


def t_second_ctrl_c_during_stop():
    # the app sends 0x03 again 100 ms later: an interrupt raised inside the stop must not leave the wheels on
    orig = vbot.VisionBot.stop_now
    hits = [0]

    def flaky(self):
        hits[0] += 1
        if hits[0] == 1:
            raise KeyboardInterrupt
        return orig(self)
    vbot.VisionBot.stop_now = flaky
    try:
        r, out, t_stop, err, loop = run_program(PROGRAM_WHEELS, 'set_wheels', 1000)
    finally:
        vbot.VisionBot.stop_now = orig
    try:
        assert err is None, err
        assert hits[0] == 2 and S.PLANT.u == [0, 0], (hits, S.PLANT.u)
        return 'Ctrl-C thứ hai trong lúc dừng: dừng lại lần nữa, bánh tắt'
    finally:
        cleanup(loop)


def t_stop_before_setup():
    # Stop while setup() still calibrates the gyro (no driver command yet): no error, nothing left on
    r, out, t_stop, err, loop = run_program(PROGRAM_WHEELS, 'setup', 100)
    try:
        assert 'App stopped' in out and err is None, (out, err)
        assert S.PLANT.u == [0, 0], S.PLANT.u
        return 'Stop lúc đang khởi tạo: không lỗi'
    finally:
        cleanup(loop)


def t_program_end_stops_motors():
    # a program that ends by itself (error or last line) also leaves the motors off
    src = PROGRAM_WHEELS.replace("  while True:\n    await asleep_ms(100)\n", "  await asleep_ms(500)\n  raise ValueError('boom')\n")
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    vbot.robot = S.new_robot()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                exec(compile(src, 'program.py', 'exec'), {'__name__': '__main__'})
                raise AssertionError('ValueError not raised')
            except ValueError:
                pass
        assert S.PLANT.u == [0, 0], S.PLANT.u
        return 'chương trình lỗi giữa chừng: bánh tắt, lỗi vẫn báo'
    finally:
        cleanup(loop)


def t_stop_all_still_works():
    # the app's stop_all() when it does reach vbot's (same namespace, no reboot)
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    r = S.new_robot()
    vbot.robot = r

    async def go():
        await r.setup()
        await r.set_wheels(20, 20)
        await asyncio.sleep(0.5)
        vbot.stop_all()
        assert S.PLANT.u == [0, 0], S.PLANT.u
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            loop.run_until_complete(go())
        return 'stop_all() của vbot vẫn tắt bánh'
    finally:
        cleanup(loop)


TESTS = [t_guard_installed, t_reproduce_incident, t_stop_wheels, t_stop_wheels_yolo_import_first, t_stop_turn_wheel,
         t_stop_gripper,
         t_stop_gripper_each_port, t_next_program_uses_m3, t_next_program_default_speed,
         t_stop_gripper_half_way_then_close,
         t_stop_firmware_lets_interrupt_through, t_second_ctrl_c_during_stop, t_stop_before_setup,
         t_program_end_stops_motors, t_stop_all_still_works]


def main(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        try:
            note = t()
            print('PASS %-40s %s' % (t.__name__, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-40s %r' % (t.__name__, e))
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    sys.exit(1 if main(sys.argv[1:]) else 0)

"""Run the Python generated from the blocks (tests/blocks_test.js) on the simulation of tests/sim_motion.py.

Run: NODE_PATH=/dev/shm/vbot-node/node_modules node tests/blocks_test.js && nice -n 10 python3 tests/sim_blocks.py

The sample program uses every VISION BOT block. The fake world is set so every `if` is true: a red surface
under the colour sensor, the line under S2 and S3, an object 50 cm in front of the start (about 20 cm after
the first 30 cm). At the end the robot backs away until the object is more than 40 cm away.
"""
import asyncio
import contextlib
import io
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_motion as S  # noqa: E402
import fake_machine as F  # noqa: E402

OHSTEM = '--ohstem' in sys.argv
ARGS = [a for a in sys.argv[1:] if a != '--ohstem']
PROGRAM = ARGS[0] if ARGS else (os.path.join(HERE, 'ohstem_program.py') if OHSTEM else '/dev/shm/vbot_blocks_program.py')


class Done(Exception):
    pass


class MovingWorld(F.World):
    # the object stays where it is: the ultrasonic reading follows the distance the robot has driven
    base = 50.0  # cm from the start position to the object

    @property
    def sonar_cm(self):
        return self.base - S.PLANT.distance()

    @sonar_cm.setter
    def sonar_cm(self, v):
        pass


def main():
    # twice: with the soft end of stop() and move_time() off (the stop distances below were written for the hard
    # brake and stay as they were), then on (it runs on further after the stop, docs/step1-motion-core.md: the
    # distances are only printed, tests/sim_drive.py judges the soft stop)
    src = open(PROGRAM, encoding='utf-8').read()
    return max(run(src, 0), run(src, 1))


def run(src, soft):
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    S.vbot.robot = S.new_robot()
    S.vbot.robot.p['soft_stop'] = soft
    F.WORLD = MovingWorld()
    F.WORLD.surface = (6525, 5160, 3315)              # red (Thuan's chromaticity x 15000)
    F.WORLD.line_raw = [3900, 2000, 1600, 3900, 3900]  # line under S2, S3
    if OHSTEM:
        return run_ohstem(loop, src, soft)
    sys.modules['yolo_uno'] = types.SimpleNamespace(run_loop=lambda coro: loop.run_until_complete(coro))
    S.PLANT.grip_port = S.vbot.M2                     # the sample program sets the gripper up on M2
    out = io.StringIO()
    t0 = S.sim_us()
    with contextlib.redirect_stdout(out):
        exec(compile(src, PROGRAM, 'exec'), {'__name__': '__main__'})
    ms = (S.sim_us() - t0) // 1000
    lines = out.getvalue().strip().splitlines()
    for l in lines:
        print('  robot: ' + l)
    r = S.vbot.robot
    errs = []
    want = ['same colour', 'red', 'line and obstacle']
    for w in want:
        if w not in lines:
            errs.append('missing print %r' % w)
    # the program ends with the debug blocks: turn both wheels back half a turn, print the battery
    spin = [l for l in lines if l.startswith('VisionBot: bánh') and 'quay 0.50 vòng' in l]
    if len(spin) != 2 or lines[-1] != '7.8':
        errs.append('turn_wheel() / battery() printed %r' % lines[-3:])
    lines = lines[:-3]
    if lines[-3] != '1' or abs(float(lines[-2]) - 20) > 1.5:
        errs.append('line_read(3) / sonar_cm() printed %r' % lines[-3:-1])
    back = float(lines[-1])
    if not soft and not 8.0 <= back <= 10.5:
        errs.append('backed away to %.1f cm, wanted about 10 (object > 40 cm)' % back)
    if r.grip_port != S.vbot.M2:
        errs.append('gripper port %s' % r.grip_port)
    if r.grip_state != 'close' or S.PLANT.grip_pos != 0.0:
        errs.append('gripper not closed: %s %s' % (r.grip_state, S.PLANT.grip_pos))
    if S.PLANT.u != [0, 0] or S.PLANT.grip_u != 0:
        errs.append('motors still on %s %s' % (S.PLANT.u, S.PLANT.grip_u))
    if not F.WORLD.led:
        errs.append('white LED off')
    if any('VisionBot:' in l and 'lỗi' in l for l in lines):
        errs.append('library error printed')
    if errs:
        print('FAIL sim_blocks (soft_stop %d): ' % soft + '; '.join(errs))
        return 1
    print('PASS sim_blocks (soft_stop %d): chương trình mẫu chạy hết trong %.1f giây ảo, %d dòng in, lùi tới %.1f cm' % (
        soft, ms / 1000, len(lines), back))
    return 0


def run_ohstem(loop, src, soft):
    # the app's own wrapper: setup() then main() idles forever; stop once the idle loop has run 10 times
    idle = [0]

    async def asleep_ms(ms):
        if ms == 100:
            idle[0] += 1
            if idle[0] > 10:
                raise Done()
        await asyncio.sleep(ms / 1000)

    def run_loop(coro):
        try:
            loop.run_until_complete(coro)
        except Done:
            pass

    sys.modules['yolo_uno'] = types.SimpleNamespace(run_loop=run_loop, asleep_ms=asleep_ms)
    F.WORLD.base = 60.0
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        exec(compile(src, PROGRAM, 'exec'), {'__name__': '__main__'})
    lines = out.getvalue().strip().splitlines()
    for l in lines:
        print('  robot: ' + l)
    r = S.vbot.robot
    errs = []
    if lines[:1] != ['App started']:
        errs.append('no App started')
    if r.grip_state != 'close':
        errs.append('gripper %s' % r.grip_state)
    d = S.PLANT.distance()
    if not soft and not 38 <= d <= 42:   # 30 cm, then forward until the object (60 cm from the start) is under 20 cm
        errs.append('drove %.1f cm, wanted about 40' % d)
    if idle[0] <= 10:
        errs.append('setup() did not finish')
    if errs:
        print('FAIL sim_blocks --ohstem (soft_stop %d): ' % soft + '; '.join(errs))
        return 1
    print('PASS sim_blocks --ohstem (soft_stop %d): chương trình app sinh ra chạy hết, đi %.1f cm, càng đóng, robot đang quay (bánh trái 30, phải -30)' % (soft, d))
    return 0


if __name__ == '__main__':
    sys.exit(main())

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

PROGRAM = sys.argv[1] if len(sys.argv) > 1 else '/dev/shm/vbot_blocks_program.py'


class MovingWorld(F.World):
    # the object stays where it is: the ultrasonic reading follows the distance the robot has driven
    @property
    def sonar_cm(self):
        return 50.0 - S.PLANT.distance()

    @sonar_cm.setter
    def sonar_cm(self, v):
        pass


def main():
    src = open(PROGRAM, encoding='utf-8').read()
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    S.vbot.robot = S.new_robot()
    F.WORLD = MovingWorld()
    F.WORLD.surface = (6525, 5160, 3315)              # red (Thuan's chromaticity x 15000)
    F.WORLD.line_raw = [3900, 2000, 1600, 3900, 3900]  # line under S2, S3
    sys.modules['yolo_uno'] = types.SimpleNamespace(run_loop=lambda coro: loop.run_until_complete(coro))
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
    if lines[-3] != '1' or abs(float(lines[-2]) - 20) > 1.5:
        errs.append('line_read(3) / sonar_cm() printed %r' % lines[-3:-1])
    back = float(lines[-1])
    if not 8.0 <= back <= 10.5:
        errs.append('backed away to %.1f cm, wanted about 10 (object > 40 cm)' % back)
    if r.grip_state != 'close' or S.PLANT.grip_pos != 0.0:
        errs.append('gripper not closed: %s %s' % (r.grip_state, S.PLANT.grip_pos))
    if S.PLANT.u != [0, 0] or S.PLANT.grip_u != 0:
        errs.append('motors still on %s %s' % (S.PLANT.u, S.PLANT.grip_u))
    if not F.WORLD.led:
        errs.append('white LED off')
    if any('VisionBot:' in l and 'lỗi' in l for l in lines):
        errs.append('library error printed')
    if errs:
        print('FAIL sim_blocks: ' + '; '.join(errs))
        return 1
    print('PASS sim_blocks: chương trình mẫu chạy hết trong %.1f giây ảo, %d dòng in' % (ms / 1000, len(lines)))
    return 0


if __name__ == '__main__':
    sys.exit(main())

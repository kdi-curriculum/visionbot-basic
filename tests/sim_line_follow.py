"""CPython simulation of robot.follow_line() (no robot needed).

Run: nice -n 10 python3 tests/sim_line_follow.py [test_name ...]

Two kinds of checks, both on the virtual clock and wheel model of tests/sim_motion.py:
  - replay: the eyes show the patterns of a real run, by distance driven (22/12, the robot reached a cross line
    while its body was still angled from the curve), or the robot is pushed against a box;
  - closed loop: the sa ban of tools/sim_line.py, the eyes see what is under them.
"""
import asyncio
import contextlib
import inspect
import io
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import sim_motion as S  # noqa: E402  (patches time/asyncio, fakes driver, gyro, machine)
import fake_machine as F  # noqa: E402
import sim_line as L  # noqa: E402

DARK, WHITE = 1600, 3900
PROGRAM = os.path.join(HERE, '..', 'examples', 'line_follow', 'try_follow_line.py')


class Tape(F.World):
    """The eyes show a pattern chosen by the distance driven: [(cm, 'S1..S5'), ...], the last one stays."""

    def __init__(self, tape):
        super().__init__()
        self.tape = tape

    @property
    def line_raw(self):
        d = S.PLANT.distance()
        pattern = self.tape[0][1]
        for cm, p in self.tape:
            if d >= cm:
                pattern = p
        return [DARK if c == '1' else WHITE for c in pattern]

    @line_raw.setter
    def line_raw(self, v):
        pass


class TurnTape(Tape):
    """Tape, and past lost_cm a thing that only shows while the body is turned rel_lo..rel_hi deg (clockwise,
    from the heading at lost_cm) and for stub_cm of driving along it: something a search finds beside the end."""

    def __init__(self, tape, lost_cm, rel_lo, rel_hi, stub_cm):
        super().__init__(tape)
        self.lost_cm, self.rel_lo, self.rel_hi, self.stub_cm = lost_cm, rel_lo, rel_hi, stub_cm
        self.h0 = None
        self.stub_at = None

    @property
    def line_raw(self):
        d = S.PLANT.distance()
        if d < self.lost_cm:
            return Tape.line_raw.fget(self)
        if self.h0 is None:
            self.h0 = S.PLANT.heading
        rel = S.PLANT.heading - self.h0
        pattern = '00000'
        if self.rel_lo <= rel <= self.rel_hi and (self.stub_at is None or d - self.stub_at < self.stub_cm):
            if self.stub_at is None:
                self.stub_at = d
            pattern = '00100'
        return [DARK if c == '1' else WHITE for c in pattern]

    @line_raw.setter
    def line_raw(self, v):
        pass


class Pushing(S.Plant):
    """Against a box: the wheels turn (and slip), the body does not."""

    def _integrate(self, dt):
        h = self.heading
        super()._integrate(dt)
        self.heading = h
        self.rot = 0.0


async def replay(tape, until='end', seconds=6.0, eye=16.1, plant=None, world=None):
    r = S.new_robot()
    if plant:
        S.PLANT = plant()
    F.WORLD = world or Tape(tape)
    r.p['line_eye_cm'] = eye
    r.p['line_log'] = True
    await r.setup()
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        task = asyncio.ensure_future(r.follow_line(20, until))
        t = 0.0
        while not task.done() and t < seconds:
            await asyncio.sleep(0.05)
            t += 0.05
        if not task.done():
            await r.stop()
        result = await task
        await asyncio.sleep(0.4)   # nothing may drive the wheels after the command has returned
    assert not r._moving and S.PLANT.u == [0, 0], 'wheels still on after %r: %s' % (result, S.PLANT.u)
    return r, result, out.getvalue(), t


def first_sweep(text):
    for line in text.splitlines():
        if ' SWEEP ' in line:
            return line.split(' SWEEP ')[1][0]
    return None


# ---------------------------------------------------------------- replay

async def t_cross_branch_right_c1():
    # 14:24, left curve: line under the left eyes, then the right branch of the cross line, then nothing
    tape = [(0, '11000'), (2.0, '11100'), (2.6, '10111'), (3.3, '00011'), (4.7, '00000')]
    r, res, text, t = await replay(tape, seconds=3.0)
    assert first_sweep(text) == 'L', 'looked %s first, the line is on the left\n%s' % (first_sweep(text), text)
    return 'quét trái trước'


async def t_cross_branch_left_c2():
    # 14:26, right curve: line under the right eyes, then the left branch of the cross line, then nothing
    tape = [(0, '00011'), (1.5, '00111'), (2.5, '11000'), (3.9, '00000')]
    r, res, text, t = await replay(tape, seconds=3.0)
    assert first_sweep(text) == 'R', 'looked %s first, the line is on the right\n%s' % (first_sweep(text), text)
    return 'quét phải trước'


async def t_two_marks_are_not_a_cross():
    # 15:39, end of the right curve: two separate marks (10011, 10001), then the line under S4: not a T
    tape = [(0, '11000'), (2.0, '00100'), (3.0, '10011'), (3.5, '10001'), (4.0, '00100'), (5.5, '00010'),
            (6.5, '00000')]
    r, res, text, t = await replay(tape, seconds=6.0)
    assert 'END' not in text, 'called the end after two separate marks\n%s' % text
    return 'không báo cuối đường'


async def t_line_goes_on_after_cross():
    # 15:47, just out of the left curve: cross line, then our line under S2 although the path bent right
    tape = [(0, '00100'), (1.0, '00010'), (16.0, '01111'), (17.0, '10110'), (18.0, '01000'), (20.0, '00000')]
    r, res, text, t = await replay(tape, seconds=8.0)
    assert ' SWEEP L ' in text, 'did not look to the left, where the line was last\n%s' % text
    return 'tìm cả bên trái'


async def t_line_still_seen_is_not_the_end():
    # 16:53 (1222_165351_fl15_c1, also 1222_155138_fl12_c1): end of the right curve, the eyes cross the first bar
    # with the body still angled, then our line stays under the right eyes (away from the bend, taken for the
    # branch of the bar) until it slides out. Called the end at 51 cm after sweeping left only: the line was on
    # the right. At a real T nothing is under the eyes any more when the line is lost (1222_165624_fl17_c1).
    tape = [(0, '11000'), (3.0, '01000'), (6.0, '11110'), (6.6, '00011'), (9.6, '00001'), (10.6, '00011')]
    r, res, text, t = await replay(tape, seconds=6.0)
    assert ' SWEEP R ' in text, 'did not look to the right, where the line still was\n%s' % text
    assert first_sweep(text) == 'R', 'looked %s first, the line is on the right\n%s' % (first_sweep(text), text)
    return 'quét phải trước, nơi vạch còn thấy'


async def t_mat_tape_after_the_t():
    # 16:50 (1222_165024_fl13_c1, chiều 1), from 103.4 cm: out of the left curve, the eyes cross the T bar under
    # 3 eyes only (01110, no wide patch), lose the line at 119.2. Sweep left 80: nothing. Sweep right: at about
    # 63 deg right of the heading at the loss (camera: -38 -> -101) a piece of black tape on the mat edge, 9 cm
    # behind and below the T, comes under S3; the robot followed it 4 cm, lost it, called the end there and drove
    # 14 cm on, off the mat. What a search finds must not lie behind where the line was last seen.
    # first 6 cm: the end of the curve (line under the left eyes, 90..103 cm on the robot), then the log from 103.4
    # (the log notes only changes of state: 11100 at 104.1 went on as 11000, and S4 slid out to S5 by 00011)
    tape = [(0, '01100'), (1.0, '11000'), (6.0, '00110'), (6.7, '11100'), (6.8, '11000'), (9.7, '01100'),
            (10.0, '00010'), (12.0, '00011'), (12.3, '00001'), (15.6, '00100'), (16.8, '01000'), (19.4, '01110'),
            (20.0, '00011'), (21.8, '00000')]
    world = TurnTape(tape, 21.8, 55, 70, 4.0)
    r, res, text, t = await replay(tape, seconds=14.0, world=world)
    after = text.split(' LOST ', 1)[-1] if ' LOST ' in text else ''
    assert world.stub_at is not None, 'the search never looked where the tape is\n%s' % text
    assert ' FOUND' not in after, 'took the tape on the mat edge for the line\n%s' % text
    assert res == 'end', (res, text)
    return 'không bám mẩu băng keo phía sau chữ T, báo cuối đường'


async def t_stuck_against_box():
    r, res, text, t = await replay([(0, '00011')], seconds=8.0, plant=Pushing)
    assert res == 'lost' and t < 4, (res, t)
    assert 'kẹt' in text, text
    return 'dừng sau %.1f giây' % t


async def t_straight_line_is_not_stuck():
    # centred line, heading constant: a long straight line must not count as stuck
    r, res, text, t = await replay([(0, '00100')], until=60, seconds=8.0)
    assert res == 'cm', (res, text)
    return 'đi hết 60 cm'


async def t_stop_cuts_it():
    r = S.new_robot()
    F.WORLD = Tape([(0, '00100')])
    await r.setup()
    task = asyncio.ensure_future(r.follow_line(20))
    await asyncio.sleep(1.0)
    await r.stop()
    res = await task
    await asyncio.sleep(0.3)
    assert res == 'cut' and S.PLANT.u == [0, 0] and not r._moving, (res, S.PLANT.u)
    return "trả 'cut', bánh tắt"


async def t_new_command_replaces_it():
    r = S.new_robot()
    F.WORLD = Tape([(0, '00100')])
    await r.setup()
    task = asyncio.ensure_future(r.follow_line(20))
    await asyncio.sleep(1.0)
    await r.set_wheels(-20, -20)
    res = await task
    await asyncio.sleep(0.5)
    assert res == 'cut' and S.PLANT.u[0] < 0 < S.PLANT.u[1], (res, S.PLANT.u)
    await r.stop()
    return 'lệnh bánh mới chạy tiếp'


async def t_wide_dark_is_lost():
    r, res, text, t = await replay([(0, '11111')], seconds=8.0)
    assert res == 'lost' and 'vùng tối rộng' in text, (res, text)
    assert S.PLANT.distance() < 12, S.PLANT.distance()
    return 'dừng sau %.1f cm' % S.PLANT.distance()


async def t_no_line_board():
    r = S.new_robot()
    F.WORLD.line_present = False
    await r.setup()
    with contextlib.redirect_stdout(io.StringIO()):
        res = await r.follow_line(20)
    assert res == 'lost' and S.PLANT.u == [0, 0], (res, S.PLANT.u)
    return "trả 'lost' ngay"


async def t_bad_until():
    r = S.new_robot()
    await r.setup()
    try:
        await r.follow_line(20, 'home')
    except ValueError as e:
        return str(e)
    raise AssertionError('no error')


# ---------------------------------------------------------------- closed loop on the sa ban

def lap(start, eye, pose=None, t_max=90.0, brake=0.08):
    """One run of the try program; returns (result word, axle distance to the far end, sim)."""
    L.BRAKE_TAU[0] = brake
    src = L.override(open(PROGRAM, encoding='utf-8').read(), {'EYE': eye})
    res, sim = L.run_one(src, start=start, eye=eye, pose=pose, t_max=t_max)
    L.BRAKE_TAU[0] = 0.01
    words = [l.split()[3].strip(',') for l in res['log'] if l.startswith('LF kết thúc')]
    far = L.PATH[-1] if start == 'ccw' else L.PATH[0]
    last = sim.trace[-1]
    return (words[0] if words else 'timeout'), ((last[1] - far[0]) ** 2 + (last[2] - far[1]) ** 2) ** 0.5, sim


def t_cross_poses():
    # the poses the camera saw before the first cross line (both directions): get past it and stay on the line
    bad = []
    for start, poses in (('ccw', [(53.3, 31.0, 91), (53.2, 28.8, 86), (52.7, 26.1, 76), (53.2, 32.8, 106)]),
                         ('cw', [(-14.2, 30.6, 92), (-13.1, 25.3, 111), (-9.6, 19.9, 122), (-15.0, 31.2, 63)])):
        for pose in poses:
            _, _, sim = lap(start, 16.1, pose=pose, t_max=16.0)
            if not any((r[5] >= 84 if start == 'ccw' else r[5] <= 86) and r[4] < 6.5 for r in sim.trace):
                bad.append((start, pose))
    assert not bad, 'did not get past the first cross line from %s' % bad
    return '8/8 vị trí qua được ngã tư đầu'


def t_end_after_search():
    # Sa ban with noise (tools/sim_follow_batch.py, 8e0e523): near the far end the eyes (16 cm ahead) leave the
    # line while the body is still in the bend. The searches turn the body, then the robot drove the rest
    # straight on in the new heading (ended beside the line, false end), found a stub of the T bar or the bend
    # behind again and again ('lost'), or stopped with 'lost' when the line ran out under an outer eye.
    # ccw 18: past the second cross bar our line came back under S2 at once and was taken for a branch: the end
    # of a straight T, no search. Robot run 1222_165024_fl13_c1: found the T bar stem, drove 14 cm off the mat.
    # The axle must end near the end of the line, whatever the searches did.
    import sim_follow_batch as B
    bad = []
    # every run of seeds 0..19 that failed on 8e0e523 (seeds 20..39 were kept apart to check the fix)
    for start, seed in (('ccw', 8), ('ccw', 15), ('ccw', 18), ('cw', 2), ('cw', 4), ('cw', 9), ('cw', 13), ('cw', 15),
                        ('cw', 17)):
        src = open(PROGRAM, encoding='utf-8').read()
        res, sim = L.run_one(src, start=start, eye=16.1, seed=seed, noise=True, t_max=90)
        why, dist, _ = B.classify(res, sim, start)
        if why != 'ok':
            bad.append('%s %d: %s %.1f cm' % (start, seed, why, dist))
    assert not bad, bad
    return '9/9 lượt có nhiễu dừng gần cuối vạch'


def t_laps():
    out = []
    bad = []
    for eye in (4.5, 16.1):
        for start in ('ccw', 'cw'):
            word, dist, sim = lap(start, eye)
            out.append('%.1f %s %s %.1f cm' % (eye, start, word, dist))
            if word != 'end' or dist > 6:
                bad.append(out[-1])
    assert not bad, bad
    return '; '.join(out)


def main(names):
    tests = [(k, v) for k, v in globals().items() if k.startswith('t_') and callable(v)]
    failed = 0
    for name, fn in tests:
        if names and name not in names:
            continue
        S.VT[0] = 0.0
        try:
            if inspect.iscoroutinefunction(fn):
                loop = S.VirtualLoop()
                asyncio.set_event_loop(loop)
                try:
                    msg = loop.run_until_complete(fn())
                finally:
                    for t in asyncio.all_tasks(loop):
                        t.cancel()
                    loop.run_until_complete(asyncio.sleep(0))
                    loop.close()
            else:
                msg = fn()
            print('PASS %-32s %s' % (name, msg))
        except Exception as e:  # noqa: BLE001
            failed += 1
            print('FAIL %-32s %s: %s' % (name, type(e).__name__, e))
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))

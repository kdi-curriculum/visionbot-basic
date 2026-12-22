"""2D top-view simulation of line following on the oval sa ban (docs/research/line-follow.md).

Runs a real app program (the same .py file that goes to the robot through app.ohstem.vn) on vbot.py with the
virtual clock and wheel physics of tests/sim_motion.py, plus:
  - the sa ban of 21/12 (results/handoff/linefollow/NHAT-KY-CHAY.md, fitted on anh3.jpg projected to the floor
    with demo/chay-that/localize.py): two straights, two half circles R 15 cm, 2 cross bars, the T at the end,
    the gap, the black tapes on the right and top mat edges, light floor around the mat;
  - a 5-eye line board (Line5: S1 left .. S5 right, 0.87 cm apart, spot radius 0.35 cm, threshold 3000)
    whose row sits EYE cm in front of the wheel axle;
  - turning in place with slip (set_wheels 25 = ~93 deg/s), the turning point 3.4 cm in front of the axle,
    random wheel slip, eye misreads, start pose noise;
  - the program loop of the app at ~51 reads/s (asleep_ms(3) takes ~20 ms on the robot).

Coordinates: track frame in cm, x along the straights (floor frame rotated by +12.4 deg), y across, heading
counter-clockwise from +x. The free end of the lower right straight is (29.5, 16.7), the T is at x = 14.9.

  nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py            # one lap, both start ends
  nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py --seeds 20 --noise
  nice -n 10 python3 tools/sim_line.py prog.py --set EYE=10 --eye 10 --trace /dev/shm/t.json
"""
import argparse
import asyncio
import contextlib
import io
import json
import math
import os
import random
import re
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import sim_motion as S  # noqa: E402
import fake_machine as F  # noqa: E402
import sim_smooth  # noqa: E402

# ---------------------------------------------------------------- track (cm)

Y_LO, Y_HI = 16.7, 46.7          # the two long lines
R = 15.0                         # half circles
CX_R, CX_L, CY = 43.6, -3.1, 31.7
X_FREE = 29.5                    # free end of the lower right straight (start of "1 vòng")
X_T = 14.9                       # the T bar (end of the lower left straight)
HALF = 0.9                       # line 1.8 cm wide
BARS = (32.25, 7.84)             # cross bars on the top straight
BAR_HALF_LEN = 5.8
MAT = (-25.5, 64.0, 6.3, 58.9)   # the mat; the tiles around it are light (photo of the empty floor, 22/12)
RIGHT_TAPE = (64.0, 68.0)        # black tape along the right mat edge
TOP_TAPE = (9.8, 61.0, 56.75)    # black tape on the top mat edge: x range, lower edge y

MAIN, BAR, TBAR, EDGE = 1, 2, 3, 4
LABELS = {0: 'white', MAIN: 'main', BAR: 'cross bar', TBAR: 'T bar', EDGE: 'mat edge'}

PITCH = 0.87     # cm between eyes (demo/chay-that/README.md 29/11)
SPOT = 0.35      # cm radius of one eye spot
WHITE, BLACK = 3900, 1600
THRESHOLD = 3000


def _seg_d(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = 0.0 if t < 0 else (1.0 if t > 1 else t)
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def label_at(x, y):
    # what is under the point (x, y): 0 white, MAIN, BAR, TBAR, EDGE
    if RIGHT_TAPE[0] <= x <= RIGHT_TAPE[1] and MAT[2] <= y <= MAT[3]:
        return EDGE
    if x < MAT[0] or x > MAT[1] or y < MAT[2] or y > MAT[3]:
        return 0
    if TOP_TAPE[0] <= x <= TOP_TAPE[1] and y >= TOP_TAPE[2]:
        return EDGE
    if abs(x - X_T) <= 1.0 and abs(y - Y_LO) <= BAR_HALF_LEN:
        return TBAR
    for bx in BARS:
        if abs(x - bx) <= HALF and abs(y - Y_HI) <= BAR_HALF_LEN:
            return BAR
    # main path
    if X_FREE <= x <= CX_R and abs(y - Y_LO) <= HALF:
        return MAIN
    if X_T >= x >= CX_L and abs(y - Y_LO) <= HALF:
        return MAIN
    if CX_L <= x <= CX_R and abs(y - Y_HI) <= HALF:
        return MAIN
    if x > CX_R and abs(math.hypot(x - CX_R, y - CY) - R) <= HALF:
        return MAIN
    if x < CX_L and abs(math.hypot(x - CX_L, y - CY) - R) <= HALF:
        return MAIN
    return 0


def main_path(step=0.2):
    # centre line from the free end to the T, list of (x, y), and the arc length of each point
    pts = []
    x = X_FREE
    while x < CX_R:
        pts.append((x, Y_LO)); x += step
    n = int(math.pi * R / step)
    for i in range(n):
        a = -math.pi / 2 + math.pi * i / n
        pts.append((CX_R + R * math.cos(a), CY + R * math.sin(a)))
    x = CX_R
    while x > CX_L:
        pts.append((x, Y_HI)); x -= step
    for i in range(n):
        a = math.pi / 2 + math.pi * i / n
        pts.append((CX_L + R * math.cos(a), CY + R * math.sin(a)))
    x = CX_L
    while x <= X_T:
        pts.append((x, Y_LO)); x += step
    s = [0.0]
    for i in range(1, len(pts)):
        s.append(s[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return pts, s


PATH, PATH_S = main_path()
PATH_LEN = PATH_S[-1]

# raster of labels, 1 mm cells, built once per process
GX0, GY0, GW, GH = -30.0, 0.0, 1000, 650   # x -30..70, y 0..65
_GRID = [None]


def grid():
    if _GRID[0] is None:
        g = bytearray(GW * GH)
        for j in range(GH):
            y = GY0 + (j + 0.5) / 10
            row = j * GW
            for i in range(GW):
                g[row + i] = label_at(GX0 + (i + 0.5) / 10, y)
        _GRID[0] = g
    return _GRID[0]


def lab(x, y):
    i = int((x - GX0) * 10)
    j = int((y - GY0) * 10)
    if i < 0 or j < 0 or i >= GW or j >= GH:
        return 0
    return _GRID[0][j * GW + i]


SPOT_PTS = [(0.0, 0.0)] + [(SPOT * 0.7 * math.cos(a), SPOT * 0.7 * math.sin(a)) for a in
                           [k * math.pi / 3 for k in range(6)]]


def nearest(x, y, lo=0, hi=None):
    # (distance to the main path centre line, arc length s of the nearest point)
    best = 1e9
    bi = 0
    hi = len(PATH) if hi is None else hi
    for k in range(lo, hi, 5):
        px, py = PATH[k]
        d = (px - x) ** 2 + (py - y) ** 2
        if d < best:
            best, bi = d, k
    for k in range(max(0, bi - 5), min(len(PATH), bi + 6)):
        px, py = PATH[k]
        d = (px - x) ** 2 + (py - y) ** 2
        if d < best:
            best, bi = d, k
    return math.sqrt(best), PATH_S[bi]


# ---------------------------------------------------------------- robot body and sensor

ROT_TAU = [0.08]   # s, yaw lag of the body (sim_motion.Plant)
ARC_SLIP = [0.5]   # 0: only wheels running against each other scrub, 1: any speed difference (sim_motion.Plant)
PLANT_NAME = ['robot']  # wheel motor model: 'robot' (sim_smooth.robot_plant) or 'base' (sim_motion.Plant)
BRAKE_TAU = [0.01]  # s, how fast a braked wheel stops. The robot coasts further: 1222_101821 shows about 9 deg
#                     after a search turn at speed 20, which is about 0.08 (--brake-tau)


class LinePlant(S.Plant):
    """sim_motion.Plant plus the pose on the sa ban, slip, the turning point ahead of the axle."""

    def __init__(self, x, y, th_deg, rng, noise):
        super().__init__()
        self.rng = rng
        self.wx, self.wy = x, y
        self.th0 = th_deg
        self.turn_ratio = noise.get('turn_ratio', 3.0)      # wheel deg per robot deg in place (93 deg/s at 25)
        self.pivot = noise.get('pivot', 3.4)                # cm ahead of the axle (29/11 webcam)
        self.k = [noise.get('k_left', 1.0), noise.get('k_right', 1.0)]   # ground / encoder
        self.arc_slip = noise.get('arc_slip', ARC_SLIP[0])
        self.slip_rate = noise.get('slip_rate', 0.0)        # random slip bursts per second
        self.slip_until = 0.0
        self.slip_wheel = 0
        self.dist_ground = 0.0

    def world_heading(self):
        return self.th0 - self.heading   # Plant heading is clockwise

    def _integrate(self, dt):
        # wheels: the motor model of sim_motion.Plant (--plant robot: fitted to the robot trace of 21/12);
        # the body pose is computed here
        body = (self.heading, self.rot, self.x, self.y)
        before = list(self.w)
        super()._integrate(dt)
        self.heading, self.rot, self.x, self.y = body
        for i in range(2):
            if self.brake[i]:
                w = before[i] * max(0.0, 1 - dt / BRAKE_TAU[0])
                self.th[i] += (w - self.w[i]) * dt
                self.w[i] = w
        t = S.VT[0]
        if self.slip_rate and t >= self.slip_until and self.rng.random() < self.slip_rate * dt:
            self.slip_until = t + 0.15
            self.slip_wheel = self.rng.randrange(2)
        kl, kr = self.k
        if t < self.slip_until:
            if self.slip_wheel == 0:
                kl *= 0.6
            else:
                kr *= 0.6
        vl = self.w[0] * self.sign[0] * kl
        vr = self.w[1] * self.sign[1] * kr
        # share of the motion where the wheels run against each other (1 = in place, 0 = straight or one
        # wheel still): only that part scrubs the tyres (sim_motion.Plant counts any difference as scrubbing)
        spin_any = abs(vl - vr) / (abs(vl) + abs(vr) + 1e-6)
        spin_opp = max(0.0, (abs(vl - vr) - abs(vl + vr)) / (abs(vl) + abs(vr) + 1e-6))
        spin = self.arc_slip * spin_any + (1 - self.arc_slip) * spin_opp
        ratio = 1.794 + (self.turn_ratio - 1.794) * spin
        rot_target = (vl - vr) / 2 / ratio
        self.rot += (rot_target - self.rot) * min(1, dt / ROT_TAU[0])
        self.heading += self.rot * dt
        fwd = (vl + vr) / 2 * math.pi * 6.5 / 360
        h = math.radians(self.world_heading())
        om = -math.radians(self.rot)                # ccw rad/s
        c = self.pivot * spin
        self.wx += (fwd * math.cos(h) + c * om * math.sin(h)) * dt
        self.wy += (fwd * math.sin(h) - c * om * math.cos(h)) * dt
        self.dist_ground += fwd * dt


class LineWorld(F.World):
    """fake_machine.World whose line board looks at the sa ban under the plant."""

    def __init__(self, sim):
        super().__init__()
        self.sim = sim

    @property
    def line_raw(self):
        return self.sim.read_eyes()

    @line_raw.setter
    def line_raw(self, v):
        pass


DIAG = [False]


def line_angles(x, y, h, L):
    # angles (deg, left positive, from heading h) where the circle of radius L around (x, y) meets the main line
    out = []
    prev = None
    for k in range(0, len(PATH), 2):
        px, py = PATH[k]
        r = math.hypot(px - x, py - y) - L
        if prev is not None and (r > 0) != (prev > 0):
            a = math.degrees(math.atan2(py - y, px - x)) - h
            out.append(round((a + 180) % 360 - 180))
        prev = r
    return out


class Done(Exception):
    pass


# ---------------------------------------------------------------- one run

START = {
    # axle on the line at the free end, facing +x (counter-clockwise first)
    'ccw': (X_FREE + 0.5, Y_LO, 0.0),
    # axle at the T, facing -x (clockwise first)
    'cw': (X_T - 0.5, Y_LO, 180.0),
}

NOISE = {  # ranges for --noise (uniform), all off by default
    'start_xy': 3.0, 'start_deg': 10.0, 'misread': 0.003, 'slip_rate': 0.5, 'k': 0.03,
    'turn_ratio': (2.7, 3.3), 'pivot': (2.0, 4.5), 'loop_ms': (17, 23), 'arc_slip': (0.3, 0.7),
}
KINDS = ('start', 'read', 'slip', 'body')


def override(src, sets):
    for k, v in sets.items():
        src, n = re.subn(r'^(%s)\s*=\s*[^#\n]*' % re.escape(k), r'\g<1> = %s ' % v, src, count=1, flags=re.M)
        if not n:
            raise ValueError('no constant %s in program' % k)
    return src


class Sim:
    def __init__(self, src, start='ccw', eye=15.0, seed=0, noise=False, t_max=150.0, trace=False, eye_err=0.0,
                 pose=None, loop_ms=None):
        self.src = src
        self.eye = eye
        self.rng = random.Random(seed)
        r = self.rng
        x, y, h = pose or START[start]
        nz = {}
        if noise:
            # noise=True: everything; or a string of kinds: start, read, slip, body (turn ratio, pivot, arc slip)
            kinds = KINDS if noise is True else noise.split(',')
            a = r.uniform(0, 2 * math.pi)
            d = NOISE['start_xy'] * math.sqrt(r.random())
            dh = r.uniform(-NOISE['start_deg'], NOISE['start_deg'])
            if 'start' in kinds:
                # axle offset (any direction) and heading error
                x += d * math.cos(a)
                y += d * math.sin(a)
                h += dh
            body = {'turn_ratio': r.uniform(*NOISE['turn_ratio']), 'pivot': r.uniform(*NOISE['pivot']),
                    'arc_slip': r.uniform(*NOISE['arc_slip'])}
            slip = {'k_left': 1 - r.uniform(0, NOISE['k']), 'k_right': 1 - r.uniform(0, NOISE['k']),
                    'slip_rate': NOISE['slip_rate']}
            if 'body' in kinds:
                nz.update(body)
            if 'slip' in kinds:
                nz.update(slip)
            self.misread = NOISE['misread'] if 'read' in kinds else 0.0
            lm = r.uniform(*NOISE['loop_ms'])
            self.loop_ms = lm if 'read' in kinds else 19.6
        else:
            self.misread = 0.0
            self.loop_ms = 19.6
        if loop_ms:
            self.loop_ms = loop_ms + (self.loop_ms - 19.6 if noise else 0.0)
        self.start = start
        self.start_pose = (x, y, h)
        self.nz = nz
        self.eye_err = eye_err
        self.t_max = t_max
        self.want_trace = trace
        self.trace = []
        self.reads = 0
        self.eye_off = 0
        self.in_capture = False
        self.captures = []
        self.last_main_seen = 0.0
        self.ends = []
        self.scans = []          # with DIAG: true pose and true line directions at each 'SCAN' print           # (t, s, dev) each time the program says it reached the end of the line

    # sensor -------------------------------------------------------
    def eye_points(self):
        p = S.PLANT
        h = math.radians(p.world_heading())
        c, s = math.cos(h), math.sin(h)
        L = self.eye + self.eye_err
        ex, ey = p.wx + L * c, p.wy + L * s
        out = []
        for i in range(5):
            off = (2 - i) * PITCH          # S1 (i = 0) on the left
            out.append((ex - off * s, ey + off * c))
        return out

    def read_eyes(self):
        S.PLANT.step()
        raw = []
        labs = []
        for (x, y) in self.eye_points():
            dark = 0
            best = 0
            for dx, dy in SPOT_PTS:
                l = lab(x + dx, y + dy)
                if l:
                    dark += 1
                    if best == 0 or l == MAIN:
                        best = l
            frac = dark / len(SPOT_PTS)
            v = WHITE - (WHITE - BLACK) * frac + self.rng.gauss(0, 30)
            if self.misread and self.rng.random() < self.misread:
                v = BLACK if v > THRESHOLD else WHITE
            raw.append(int(v))
            labs.append(best if v < THRESHOLD else 0)
        self.reads += 1
        self._watch(labs)
        return raw

    def _watch(self, labs):
        # eye-level count (for debugging): reads with the board on something dark that is not the main line
        on_main = MAIN in labs
        other = [l for l in labs if l and l != MAIN]
        if other and not on_main:
            self.eye_off += 1

    def _watch_axle(self, d):
        # "bắt nhầm": the axle leaves the main line (> 3 cm) and runs onto another dark line (cross bar, T bar,
        # tape, floor edge) within 1.5 cm; one episode until the axle is back within 2 cm of the main line
        p = S.PLANT
        if self.in_capture:
            if d < 2:
                self.in_capture = False
            return
        if d <= 3:
            return
        for dx, dy in ((0, 0), (1.5, 0), (-1.5, 0), (0, 1.5), (0, -1.5)):
            l = lab(p.wx + dx, p.wy + dy)
            if l and l != MAIN:
                self.in_capture = True
                dd, s = nearest(p.wx, p.wy)
                self.captures.append({'t': round(S.VT[0] - (self.t0 or 0), 2), 'what': LABELS[l],
                                      'axle': (round(p.wx, 1), round(p.wy, 1)), 's': round(s, 1)})
                return

    # run ----------------------------------------------------------
    def run(self):
        loop = S.VirtualLoop()
        asyncio.set_event_loop(loop)
        S.VT[0] = 0.0
        robot = S.new_robot()
        S.vbot.robot = robot
        x, y, h = self.start_pose
        S.PLANT = LinePlant(x, y, h, self.rng, self.nz)
        S.I2C_COST_S = 0.0004
        if PLANT_NAME[0] == 'robot':
            sim_smooth.robot_plant(S.PLANT)
        F.WORLD = LineWorld(self)
        grid()
        self.out = io.StringIO()
        self.t0 = None
        sim = self

        async def asleep_ms(ms):
            # the app loop on the robot: asleep_ms(3) takes ~20 ms because of the background tasks
            extra = max(0.0, sim.loop_ms - 3 + sim.rng.gauss(0, 1.5)) if sim.t0 is not None else 0.0
            await asyncio.sleep((ms + extra) / 1000)

        def create_task(c):
            return asyncio.ensure_future(c)

        async def watch():
            while True:
                await asyncio.sleep(0.05)
                p = S.PLANT
                if sim.t0 is None:
                    if robot._ready:
                        sim.t0 = S.VT[0]
                        S.PLANT.wx, S.PLANT.wy = x, y   # setup may twitch the wheels: start exactly here
                        S.PLANT.th0 = h + S.PLANT.heading
                    continue
                t = S.VT[0] - sim.t0
                d, s = nearest(p.wx, p.wy)
                sim._watch_axle(d)
                sim.trace.append((round(t, 2), round(p.wx, 2), round(p.wy, 2), round(p.world_heading(), 1),
                                  round(d, 2), round(s, 1), int(robot._moving)))
                txt = sim.out.getvalue()
                if DIAG[0]:
                    nq = txt.count('SCAN')
                    while len(sim.scans) < nq:
                        sim.scans.append((round(t, 2), round(p.wx, 1), round(p.wy, 1), round(p.world_heading()),
                                          round(d, 1), round(s, 1), line_angles(p.wx, p.wy, p.world_heading(), sim.eye)))
                ne = txt.count('LF cuối đường')
                while len(sim.ends) < ne:
                    sim.ends.append((round(t, 2), round(s, 1), round(d, 1)))
                if 'LF kết thúc' in txt or 'LF dừng' in txt:
                    sim.finished = True
                    await asyncio.sleep(0.5)
                    raise Done()
                if t > sim.t_max:
                    sim.finished = False
                    raise Done()
                if not (MAT[0] <= p.wx <= MAT[1] and MAT[2] <= p.wy <= MAT[3]) and d > 12:   # left the mat
                    sim.finished = False
                    sim.off_mat = True
                    raise Done()

        def run_loop(coro):
            async def both():
                w = asyncio.ensure_future(watch())
                m = asyncio.ensure_future(coro)
                done, _ = await asyncio.wait([w, m], return_when=asyncio.FIRST_EXCEPTION)
                for t in done:
                    e = t.exception()
                    if e is not None and not isinstance(e, Done):
                        raise e
            try:
                loop.run_until_complete(both())
            except Done:
                pass

        sys.modules['yolo_uno'] = types.SimpleNamespace(run_loop=run_loop, asleep_ms=asleep_ms,
                                                         create_task=create_task)
        self.finished = False
        self.off_mat = False
        with contextlib.redirect_stdout(self.out):
            try:
                exec(compile(self.src, 'program', 'exec'), {'__name__': '__main__'})
            except Done:
                pass
        for t in asyncio.all_tasks(loop):
            t.cancel()
        try:
            loop.run_until_complete(asyncio.sleep(0))
        except Exception:
            pass
        loop.close()
        return self.result()

    def result(self):
        tr = self.trace
        lines = self.out.getvalue().splitlines()
        far = PATH_LEN if self.start == 'ccw' else 0.0
        home = 0.0 if self.start == 'ccw' else PATH_LEN
        reached = None
        for i, r in enumerate(tr):
            if abs(r[5] - far) < 4 and r[4] < 6:
                reached = i
                break
        back = False
        end_d = None
        if tr:
            last = tr[-1]
            hx, hy = PATH[0] if home == 0.0 else PATH[-1]
            end_d = math.hypot(last[1] - hx, last[2] - hy)
            back = reached is not None and end_d <= 6 and self.finished
        # away from the two ends (turning around is not line following): 12 cm from each end of the path
        mid = sorted(r[4] for r in tr if 12 < r[5] < PATH_LEN - 12)
        devs = sorted(r[4] for r in tr)
        n = len(devs)
        med = devs[n // 2] if n else None
        mx = devs[-1] if n else None
        over3 = sum(1 for d in devs if d > 3) / n if n else None
        # an end declared where the axle does not get within 6 cm of an end of the path in the next 4 s
        false_end = 0
        for e in self.ends:
            near = [r for r in tr if e[0] <= r[0] <= e[0] + 4 and r[4] < 6 and min(r[5], PATH_LEN - r[5]) < 6]
            if not near:
                false_end += 1
        ok = bool(back and mx is not None and mx <= 10 and not self.off_mat)
        return {
            'ok': ok, 'reached_far_end': reached is not None, 'back_home': back, 'finished': self.finished,
            'off_mat': self.off_mat, 'time_s': tr[-1][0] if tr else None, 'end_dist_cm': round(end_d, 1) if end_d is not None else None,
            'dev_median': med, 'dev_max': mx, 'dev_over3': round(over3, 3) if over3 is not None else None,
            'dev_max_moving': max((r[4] for r in tr if r[6]), default=None),
            'dev_mid_median': mid[len(mid) // 2] if mid else None, 'dev_mid_max': mid[-1] if mid else None,
            'dev_mid_over3': round(sum(1 for d in mid if d > 3) / len(mid), 3) if mid else None,
            'false_end': false_end, 'ends': self.ends,
            'captures': len(self.captures), 'capture_list': self.captures[:6], 'eye_off_reads': self.eye_off,
            'reads': self.reads, 'log': lines[-40:], 'start_pose': [round(v, 2) for v in self.start_pose],
            'noise': {k: round(v, 3) for k, v in self.nz.items()},
        }


def run_one(path_or_src, sets=None, **kw):
    src = path_or_src
    if '\n' not in path_or_src:
        src = open(path_or_src, encoding='utf-8').read()
    if sets:
        src = override(src, sets)
    sim = Sim(src, **kw)
    res = sim.run()
    return res, sim


def summary(results):
    n = len(results)
    ok = [r for r in results if r['ok']]
    med = sorted(r['dev_median'] for r in results if r['dev_median'] is not None)
    mx = sorted(r['dev_max'] for r in results if r['dev_max'] is not None)
    tt = sorted(r['time_s'] for r in ok)
    cap = sum(r['captures'] for r in results)
    mm = sorted(r['dev_mid_median'] for r in results if r.get('dev_mid_median') is not None)
    mx2 = sorted(r['dev_mid_max'] for r in results if r.get('dev_mid_max') is not None)
    o3 = sorted(r['dev_mid_over3'] for r in results if r.get('dev_mid_over3') is not None)
    return {
        'runs': n, 'ok': len(ok), 'ok_pct': round(100 * len(ok) / n) if n else 0,
        'dev_mid_median': mm[len(mm) // 2] if mm else None, 'dev_mid_max_median': mx2[len(mx2) // 2] if mx2 else None,
        'dev_mid_max_worst': mx2[-1] if mx2 else None, 'dev_mid_over3_median': o3[len(o3) // 2] if o3 else None,
        'dev_median': med[len(med) // 2] if med else None,
        'dev_max_median': mx[len(mx) // 2] if mx else None,
        'dev_max_worst': mx[-1] if mx else None,
        'time_median': tt[len(tt) // 2] if tt else None,
        'captures_per_run': round(cap / n, 2) if n else None,
        'false_end_runs': sum(1 for r in results if r['false_end']),
    }


def _job(args):
    path, sets, start, eye, seed, noise, eye_err, loop_ms = args
    res, _ = run_one(path, sets, start=start, eye=eye, seed=seed, noise=noise, eye_err=eye_err, loop_ms=loop_ms)
    res.pop('log', None)
    return dict(res, start=start, seed=seed, eye=eye)


def batch(path, sets=None, starts=('ccw', 'cw'), eye=15.0, seeds=1, noise=False, eye_err=0.0, procs=3, loop_ms=None):
    jobs = [(path, sets or {}, st, eye, sd, noise, eye_err, loop_ms) for st in starts for sd in range(seeds)]
    if procs > 1 and len(jobs) > 1:
        import multiprocessing as mp
        with mp.get_context('fork').Pool(procs) as pool:
            return pool.map(_job, jobs)
    return [_job(j) for j in jobs]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('program')
    ap.add_argument('--set', action='append', default=[], help='NAME=value: change a constant of the program')
    ap.add_argument('--eye', type=float, default=16.1, help='real eye row distance from the axle (cm; CAD 22/12: 16.1)')
    ap.add_argument('--eye-err', type=float, default=0.0, help='real minus programmed eye distance (cm)')
    ap.add_argument('--start', choices=['ccw', 'cw', 'both'], default='both')
    ap.add_argument('--seeds', type=int, default=1)
    ap.add_argument('--noise', nargs='?', const=True, default=False,
                    help='all noise, or a comma list of: start, read, slip, body')
    ap.add_argument('--procs', type=int, default=3)
    ap.add_argument('--trace', help='write the trace of the first run (json)')
    ap.add_argument('--log', action='store_true', help='print the program output of single runs')
    ap.add_argument('--pose', help='x,y,heading: start pose of the axle instead of --start (track frame)')
    ap.add_argument('--t-max', type=float, default=150.0)
    ap.add_argument('--loop-ms', type=float, help='program loop period on the robot (default 19.6 ms; heavy programs are slower)')
    ap.add_argument('--rot-tau', type=float, default=ROT_TAU[0])
    ap.add_argument('--arc-slip', type=float, default=ARC_SLIP[0])
    ap.add_argument('--plant', choices=['robot', 'base'], default=PLANT_NAME[0], help='wheel motor model')
    ap.add_argument('--brake-tau', type=float, default=BRAKE_TAU[0], help='s, braked wheel time constant')
    a = ap.parse_args()
    ARC_SLIP[0] = a.arc_slip
    ROT_TAU[0] = a.rot_tau
    BRAKE_TAU[0] = a.brake_tau
    PLANT_NAME[0] = a.plant
    sets = dict(s.split('=', 1) for s in a.set)
    starts = ('ccw', 'cw') if a.start == 'both' else (a.start,)
    if a.trace or a.log:
        for st in starts:
            pose = tuple(float(v) for v in a.pose.split(',')) if a.pose else None
            res, sim = run_one(a.program, sets, start=st, eye=a.eye, seed=0, noise=a.noise, eye_err=a.eye_err,
                               pose=pose, t_max=a.t_max, loop_ms=a.loop_ms)
            if a.log:
                print('\n'.join(res['log']))
            res.pop('log')
            print(st, json.dumps(res, ensure_ascii=False))
            if a.trace:
                p = a.trace if len(starts) == 1 else a.trace.replace('.json', '_%s.json' % st)
                json.dump({'trace': sim.trace, 'captures': sim.captures, 'start': st, 'program': a.program,
                           'sets': sets, 'eye': a.eye}, open(p, 'w'))
        return 0
    res = batch(a.program, sets, starts, a.eye, a.seeds, a.noise, a.eye_err, a.procs, a.loop_ms)
    for st in starts:
        rs = [r for r in res if r['start'] == st]
        print(st, json.dumps(summary(rs), ensure_ascii=False))
        for r in rs:
            if not r['ok']:
                print('   fail seed %d: far %s back %s end %.1f cm dev max %.1f cap %d off %s' % (
                    r['seed'], r['reached_far_end'], r['back_home'], r['end_dist_cm'] or -1, r['dev_max'] or -1,
                    r['captures'], r['off_mat']))
    print('all', json.dumps(summary(res), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())

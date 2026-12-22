"""One-way runs on the sa ban simulation (tools/sim_line.py): many seeds, both directions, one table.

  nice -n 10 python3 tools/sim_follow_batch.py examples/line_follow/try_follow_line.py --seeds 0:20
  nice -n 10 python3 tools/sim_follow_batch.py prog.py --seeds 20:40 --start ccw --why

A run passes (ok) when the axle ends within 6 cm (--near) of the far end of the line (the T for 'ccw', the free end for
'cw'), it never left the mat and no end was called anywhere else (false_end of sim_line.py). The program may
stop by itself (follow_line) or keep running (a block program): the last trace pose counts. Each failure is put
in one class: false_end (an end called away from the ends), off_mat, short (stopped before the far end),
past (got there, then went on), timeout. --why prints the last LF lines of each failed run.
"""
import argparse
import math
import multiprocessing as mp
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_line as L  # noqa: E402


def classify(res, sim, start, near=6.0):
    far = L.PATH[-1] if start == 'ccw' else L.PATH[0]
    far_s = L.PATH_LEN if start == 'ccw' else 0.0
    tr = sim.trace
    last = tr[-1]
    dist = math.hypot(last[1] - far[0], last[2] - far[1])
    reached = any(abs(r[5] - far_s) < 4 and r[4] < 6 for r in tr)
    if res['false_end']:
        why = 'false_end'
    elif res['off_mat']:
        why = 'off_mat'
    elif dist <= near:
        why = 'ok'
    elif reached:
        why = 'past'
    elif not sim.finished and tr[-1][0] >= sim.t_max - 1:
        why = 'timeout'
    else:
        why = 'short'
    return why, dist, max(r[5] if start == 'ccw' else L.PATH_LEN - r[5] for r in tr)


def job(args):
    path, start, seed, eye, t_max, sets, near, noise = args
    src = open(path, encoding='utf-8').read()
    if sets:
        src = L.override(src, sets)
    res, sim = L.run_one(src, start=start, eye=eye, seed=seed, noise=noise, t_max=t_max)
    why, dist, prog = classify(res, sim, start, near)
    lf = [l for l in res['log'] if l.startswith('LF')][-8:]
    return start, seed, why, round(dist, 1), round(prog, 1), lf


def run(path, starts, seeds, eye=16.1, t_max=90.0, sets=None, procs=3, near=6.0, noise=True):
    jobs = [(path, st, sd, eye, t_max, sets or {}, near, noise) for st in starts for sd in seeds]
    with mp.get_context('fork').Pool(procs) as pool:
        return pool.map(job, jobs)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('program')
    ap.add_argument('--seeds', default='0:20', help='a:b, seeds a .. b-1')
    ap.add_argument('--start', choices=['ccw', 'cw', 'both'], default='both')
    ap.add_argument('--eye', type=float, default=16.1)
    ap.add_argument('--t-max', type=float, default=90.0)
    ap.add_argument('--set', action='append', default=[], help='NAME=value: change a constant of the program')
    ap.add_argument('--procs', type=int, default=3)
    ap.add_argument('--why', action='store_true')
    ap.add_argument('--noise', default='all', help="all (default), or a comma list of start, read, slip, body")
    ap.add_argument('--near', type=float, default=6.0, help='cm: the axle ends this close to the far end (block '
                    'programs stop when the eyes, 16 cm ahead, run off the end: 12)')
    a = ap.parse_args()
    lo, hi = (int(v) for v in a.seeds.split(':'))
    starts = ('ccw', 'cw') if a.start == 'both' else (a.start,)
    sets = dict(s.split('=', 1) for s in a.set)
    out = run(a.program, starts, range(lo, hi), a.eye, a.t_max, sets, a.procs, a.near,
              True if a.noise == 'all' else a.noise)
    for st in starts:
        rows = [r for r in out if r[0] == st]
        ok = sum(1 for r in rows if r[2] == 'ok')
        kinds = {}
        for r in rows:
            if r[2] != 'ok':
                kinds.setdefault(r[2], []).append(r[1])
        print('%s ok %d/%d %s' % (st, ok, len(rows), ' '.join('%s %s' % (k, v) for k, v in sorted(kinds.items()))))
        if a.why:
            for r in rows:
                if r[2] != 'ok':
                    print('  seed %d %s, cách đích %.1f cm, đi tới s %.1f' % (r[1], r[2], r[3], r[4]))
                    for line in r[5]:
                        print('     ' + line)


if __name__ == '__main__':
    main()

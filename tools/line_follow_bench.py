"""Run the comparison of docs/research/line-follow.md on tools/sim_line.py and print the tables (Markdown).

  nice -n 10 python3 tools/line_follow_bench.py algos  --seeds 16 --out /dev/shm/lf_algos.json
  nice -n 10 python3 tools/line_follow_bench.py noise  --seeds 16      # best program, one noise kind at a time
  nice -n 10 python3 tools/line_follow_bench.py eye    --seeds 12      # eye row distance 3..15 cm
  nice -n 10 python3 tools/line_follow_bench.py eyeerr --seeds 12      # programmed EYE differs from the robot

Each row: 2 runs without noise (one per start end) and 2 x seeds runs with every noise on (start pose +-3 cm /
+-10 deg, eye misreads, wheel slip, turning slip and turning point, program loop period).
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_line as L  # noqa: E402

EX = os.path.join(L.ROOT, 'examples', 'line_follow')
LF2 = os.path.join(EX, 'lf2_app.py')

ALGOS = [
    # (label, program, constants)
    ('A  PD (lf_pd, K 8 như lf2)', 'lf_pd.py', {'K': 8}),
    ('A  PD (lf_pd, K 4)', 'lf_pd.py', {'K': 4}),
    ('B  quét rồi đi, quét đều ±50° (lf_scan BIAS 0 = lf_scan5)', 'lf_scan.py', {'BIAS': 0}),
    ('B  quét rồi đi, lệch về phía cua (lf_scan = lf_scan7)', 'lf_scan.py', {}),
    ('D  nhớ đường, lượt về quét lại (lf_map REUSE 0)', 'lf_map.py', {'REUSE': 0}),
    ('D+ nhớ đường, lượt về theo đường đã nhớ (lf_map)', 'lf_map.py', {'REUSE': 1}),
]

EYES = {
    # best settings found per eye distance (docs/research/line-follow.md)
    'lf_pd.py': {3: {'K': 4}, 5: {'K': 4}, 8: {'K': 8}, 10: {'K': 6}, 15: {'K': 4}},
    'lf_map.py': {3: {'LOOK': 2, 'MARGIN': 0.8}, 5: {'LOOK': 3, 'MARGIN': 1.5}, 8: {'LOOK': 4, 'MARGIN': 2},
                  10: {'LOOK': 5, 'MARGIN': 3}, 15: {}},
}


def row(label, prog, sets, seeds, eye=15.0, eye_err=0.0, noise=True):
    path = prog if os.path.isabs(prog) else os.path.join(EX, prog)
    if 'EYE' not in sets and 'lf2_app' not in prog:
        sets = dict(sets, EYE=eye)   # the program believes the real eye distance (bảng trong báo cáo: 15 cm)
    nom = L.batch(path, sets, ('ccw', 'cw'), eye, 1, False, eye_err, 2)
    noi = L.batch(path, sets, ('ccw', 'cw'), eye, seeds, noise, eye_err, 3) if seeds else []
    return {'label': label, 'prog': prog, 'sets': sets, 'eye': eye, 'eye_err': eye_err, 'noise_kind': noise,
            'nominal': L.summary(nom), 'noise': L.summary(noi) if noi else None,
            'nominal_runs': nom, 'noise_runs': noi}


def fmt(v, nd=1):
    return '–' if v is None else (('%.' + str(nd) + 'f') % v).replace('.', ',')


def table_follow(rows, first='Chương trình, khoảng cách mắt–trục'):
    # line following only: samples more than 12 cm from both ends of the path (no turning around)
    out = ['| %s | Không nhiễu: lệch trung vị, max | Có nhiễu: lệch trung vị | lệch max (trung vị các lượt; tệ nhất) | thời gian > 3 cm | xong "1 vòng" |' % first,
           '|---|---|---|---|---|---|']
    for r in rows:
        n = r['nominal']
        z = r['noise'] or {}
        out.append('| %s | %s; %s cm | %s cm | %s; %s cm | %s%% | %s |' % (
            r['label'], fmt(n['dev_mid_median']), fmt(n['dev_mid_max_worst']), fmt(z.get('dev_mid_median')),
            fmt(z.get('dev_mid_max_median')), fmt(z.get('dev_mid_max_worst')),
            fmt(100 * z['dev_mid_over3_median'], 0) if z.get('dev_mid_over3_median') is not None else '–',
            ('%d/2 không nhiễu, %d%% có nhiễu' % (n['ok'], z['ok_pct'])) if z else '–'))
    return '\n'.join(out)


def table(rows, first='Thuật toán'):
    out = ['| %s | Không nhiễu: xong / 2, lệch trung vị, max, thời gian | Có nhiễu: xong | lệch trung vị | lệch max (trung vị các lượt; tệ nhất) | thời gian (trung vị) | bắt nhầm / lượt | tưởng hết đường |' % first,
           '|---|---|---|---|---|---|---|---|']
    for r in rows:
        n = r['nominal']
        z = r['noise'] or {}
        out.append('| %s | %d/2, %s, %s cm, %s s | %s | %s cm | %s; %s cm | %s s | %s | %s |' % (
            r['label'], n['ok'], fmt(n['dev_median']), fmt(n['dev_max_worst']), fmt(n['time_median'], 0),
            ('%d/%d (%d%%)' % (z['ok'], z['runs'], z['ok_pct'])) if z else '–', fmt(z.get('dev_median')),
            fmt(z.get('dev_max_median')), fmt(z.get('dev_max_worst')), fmt(z.get('time_median'), 0),
            fmt(z.get('captures_per_run')), ('%d lượt' % z['false_end_runs']) if z else '–'))
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=['algos', 'noise', 'eye', 'eyeerr', 'lf2'])
    ap.add_argument('--seeds', type=int, default=16)
    ap.add_argument('--out')
    a = ap.parse_args()
    rows = []
    if a.what == 'algos':
        for label, prog, sets in ALGOS:
            rows.append(row(label, prog, sets, a.seeds))
            print(rows[-1]['label'], json.dumps(rows[-1]['noise'], ensure_ascii=False), file=sys.stderr)
    elif a.what == 'noise':
        for kind in L.KINDS:
            for label, prog, sets in (ALGOS[1], ALGOS[5]):
                rows.append(row('%s, nhiễu %s' % (label, kind), prog, sets, a.seeds, noise=kind))
                print(rows[-1]['label'], json.dumps(rows[-1]['noise'], ensure_ascii=False), file=sys.stderr)
    elif a.what == 'eye':
        for prog, per in EYES.items():
            for eye, sets in per.items():
                rows.append(row('%s, mắt %d cm' % (prog, eye), prog, dict(sets, EYE=eye), a.seeds, eye=float(eye)))
                print(rows[-1]['label'], json.dumps(rows[-1]['noise'], ensure_ascii=False), file=sys.stderr)
    elif a.what == 'eyeerr':
        for err in (-2.0, 2.0):
            for label, prog, sets in (ALGOS[1], ALGOS[5]):
                rows.append(row('%s, mắt thật %+.0f cm so với EYE' % (label, err), prog, sets, a.seeds, eye_err=err))
                print(rows[-1]['label'], json.dumps(rows[-1]['noise'], ensure_ascii=False), file=sys.stderr)
    elif a.what == 'lf2':
        # the real lf2 block program (results/, not in git): only the first leg, it has no turn
        r = L.batch(LF2, {}, ('ccw', 'cw'), 15.0, 1, False, 0.0, 2)
        print(json.dumps([{k: v for k, v in x.items() if k != 'log'} for x in r], ensure_ascii=False, indent=1))
        return 0
    print(table(rows, 'Thuật toán' if a.what != 'eye' else 'Chương trình, khoảng cách mắt–trục'))
    print()
    print(table_follow(rows, 'Thuật toán' if a.what != 'eye' else 'Chương trình, khoảng cách mắt–trục'))
    if a.out:
        json.dump(rows, open(a.out, 'w'), ensure_ascii=False)
    return 0


if __name__ == '__main__':
    sys.exit(main())

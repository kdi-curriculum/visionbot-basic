"""Bảng sai quãng, sai góc và chuyển động ở cuối lệnh từ số đo đã ghi (dùng cho docs/research/encoder-gyro-control.md).

Chạy: python3 docs/research/scripts/phan_tich.py <thư mục results> (thư mục git bỏ qua, có handoff/, trace/)
Chỉ cần thư viện chuẩn.
"""
import csv
import math
import re
import statistics as st
import sys

R = sys.argv[1].rstrip('/') + '/'
CM = math.pi * 6.5 / 360
OLD = ('chk_', 'speed50', 'speed100', 'fwd', 'back', 'turn', 'spin')   # 21/12, before PR #4


def rows():
    for line in open(R + 'handoff/nghien-cuu-dieu-khien/so-lieu.txt', encoding='utf-8'):
        yield line.rstrip('\n')


def speed_of(cmd):
    return float(cmd.split()[-1])


straight, turns = [], []
for line in rows():
    m = re.match(r'(\S+)\s+((?:fwd|back|time) .*?)\s+enc\s+([-\d.]+) cam\s+([-\d.]+) ratio \S+ \| gyro\s+([-\d.]+) cam\s+([-\d.]+)', line)
    if m:
        tag, cmd = m[1], m[2].strip()
        if cmd.split()[1] in ('left', 'right'):
            continue
        e, c = float(m[3]), float(m[4])
        straight.append((tag, speed_of(cmd), 'lùi' if e < 0 else 'tiến', abs(e), c - e, float(m[6]) - float(m[5]),
                         'cũ' if tag.startswith(OLD) else 'PR4'))
    m = re.match(r'(\S+)\s+turn (left|right) (\d+) \d+\s+gyro\s+([-\d.]+) cam_cw\s+([-\d.]+).*gyro_ok 1', line)
    if m:
        deg = int(m[3])
        sign = 1 if m[2] == 'right' else -1
        gyro = sign * float(m[4])
        cam = sign * float(m[5])
        cam = gyro + ((cam - gyro + 180) % 360 - 180)         # the camera only knows the heading modulo 360
        turns.append((m[1], deg, m[2], gyro - deg, cam - gyro, 'PR4' if m[1].startswith('v2') else 'cũ'))

print('== Sai quãng = camera - encoder (cm, dương = robot lệch về phía mũi); n = số lượt')
print('tốc độ chiều  bộ điều khiển | n | quãng encoder cm | sai tb | sd | min | max')
keys = sorted({(r[1], r[2], r[6]) for r in straight})
for k in keys:
    g = [r for r in straight if (r[1], r[2], r[6]) == k]
    d = [r[4] for r in g]
    print('%5.0f %-5s %-4s | %2d | %4.1f..%4.1f | %+5.1f | %4.2f | %+5.1f | %+5.1f' % (
        k + (len(g), min(r[3] for r in g), max(r[3] for r in g), st.mean(d),
             st.stdev(d) if len(d) > 1 else 0, min(d), max(d))))


def loo(data, model):
    # leave one run out: rms of the error left after predicting each run from the others
    res = []
    for i, x in enumerate(data):
        rest = data[:i] + data[i + 1:]
        res.append(x[4] - model(rest, x))
    return math.sqrt(sum(v * v for v in res) / len(res))


def m_none(rest, x):
    return 0.0


def m_scale(rest, x):
    # wheel diameter / ticks wrong: error proportional to the signed encoder distance
    k = sum(r[4] * r[3] * (1 if r[2] == 'tiến' else -1) for r in rest) / sum(r[3] ** 2 for r in rest)
    return k * x[3] * (1 if x[2] == 'tiến' else -1)


def m_const(rest, x):
    return st.mean(r[4] for r in rest)


def m_speed(rest, x):
    # shift toward the nose that depends on the speed only
    g = [r[4] for r in rest if r[1] == x[1]]
    return st.mean(g) if g else st.mean(r[4] for r in rest)


print('\n== Kiểm chéo bỏ một lượt: rms sai còn lại (cm)')
for name, data in (('mọi lượt', straight), ('chỉ bộ điều khiển PR4', [r for r in straight if r[6] == 'PR4'])):
    print('%-22s n=%2d | không bù %.2f | tỉ lệ quãng %.2f | hằng số %.2f | theo tốc độ %.2f' % (
        name, len(data), loo(data, m_none), loo(data, m_scale), loo(data, m_const), loo(data, m_speed)))

h = [r[5] for r in straight]
print('\n== Đi thẳng, hướng camera - gyro (độ): n=%d tb %+.2f sd %.2f max |%.1f|' % (
    len(h), st.mean(h), st.stdev(h), max(map(abs, h))))

print('\n== Quay: gyro so đích, camera so gyro (độ, theo chiều lệnh)')
for k in sorted({(t[1], t[5]) for t in turns}):
    g = [t for t in turns if (t[1], t[5]) == k]
    print('%3d %-3s n=%d | gyro-đích %+.2f (|max| %.1f) | camera-gyro tb %+.2f sd %.2f = %+.2f%%' % (
        k + (len(g), st.mean(t[3] for t in g), max(abs(t[3]) for t in g), st.mean(t[4] for t in g),
             st.stdev(t[4] for t in g), st.mean(t[4] for t in g) / k[0] * 100)))

print('\n== Trace PR4: quãng sau mẫu cuối (cm) và tốc độ bánh đỉnh trong 0,3 s đầu')
for tag, sp, way, enc, d, _, ver in straight:
    try:
        t = list(csv.DictReader(open(R + 'trace/%s.csv' % tag, encoding='utf-8')))
    except OSError:
        continue
    pos = [(int(r['ms']), (float(r['l']) + float(r['r'])) / 2 * CM) for r in t]
    moved = abs(pos[-1][1] - pos[0][1])
    v0 = max(abs(b[1] - a[1]) * 1000 / (b[0] - a[0]) for a, b in zip(pos, pos[1:]) if b[0] <= 320)
    print('%-22s tốc độ %3.0f: trong trace %5.1f, cả lệnh %5.1f, sau trace %+4.1f | 0,3 s đầu tối đa %4.1f cm/s | sai %+.1f'
          % (tag, sp, moved, enc, enc - moved, v0, d))

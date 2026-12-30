"""Draw traces of tools/sim_line.py on the sa ban (needs matplotlib).

  uv run --with matplotlib python3 tools/plot_line_sim.py out.png trace1.json [trace2.json ...]
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))


def track_image():
    # label grid at 2 mm, without importing the vbot simulation
    import sim_line as L
    xs = [L.GX0 + (i + 0.5) / 5 for i in range(L.GW // 2)]
    ys = [L.GY0 + (j + 0.5) / 5 for j in range(L.GH // 2)]
    return [[L.label_at(x, y) for x in xs] for y in ys], (L.GX0, L.GX0 + L.GW / 10, L.GY0, L.GY0 + L.GH / 10), L


def main():
    out = sys.argv[1]
    files = sys.argv[2:]
    img, ext, L = track_image()
    n = len(files)
    cols = min(n, 2)
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(9 * cols, 6 * rows), squeeze=False)
    axes = [[a for r in axes for a in r]]
    cmap = ListedColormap(['#ffffff', '#222222', '#555555', '#884400', '#3355aa'])
    for ax, f in zip(axes[0], files):
        d = json.load(open(f))
        tr = d['trace']
        ax.imshow(img, origin='lower', extent=ext, cmap=cmap, vmin=0, vmax=4, interpolation='nearest')
        xs = [r[1] for r in tr]
        ys = [r[2] for r in tr]
        eye = d.get('eye', 15)
        ex = [r[1] + eye * math.cos(math.radians(r[3])) for r in tr]
        ey = [r[2] + eye * math.sin(math.radians(r[3])) for r in tr]
        ax.plot(ex, ey, '-', color='#ffaa00', lw=0.6, label='hàng mắt (S3)')
        sc = ax.scatter(xs, ys, c=[r[4] for r in tr], s=4, cmap='RdYlGn_r', vmin=0, vmax=6, zorder=3)
        for c in d.get('captures', []):
            ax.plot(*c['axle'], 'mx', ms=10, mew=2)
        ax.plot(xs[0], ys[0], 'bo', ms=6, label='trục lúc xuất phát')
        ax.plot(xs[-1], ys[-1], 'bs', ms=6, label='trục lúc dừng')
        ax.legend(loc='lower left', fontsize=8)
        devs = sorted(r[4] for r in tr)
        title = d.get('title') or '%s %s' % (os.path.basename(d.get('program', '')), d.get('start', ''))
        ax.set_title('%s\nlệch trục trung vị %.1f cm, lớn nhất %.1f cm, %.0f s' % (title, devs[len(devs) // 2], devs[-1], tr[-1][0]))
        ax.set_xlim(-25, 66)
        ax.set_ylim(5, 60)
        ax.set_aspect('equal')
        ax.set_xlabel('x (cm, dọc đoạn thẳng)')
        ax.set_ylabel('y (cm)')
        fig.colorbar(sc, ax=ax, shrink=0.6, label='lệch trục so với vạch (cm)')
    for ax in axes[0][n:]:
        ax.axis('off')
    plt.tight_layout()
    plt.savefig(out, dpi=90)


if __name__ == '__main__':
    main()

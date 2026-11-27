#!/usr/bin/env python3
"""Raw local curb cuts only; no changes to point labels or map output."""
from workspace_runtime import activate
ROOT = activate()
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder = ROOT / 'outputs_east_access'
        d = np.load(folder / 'roi.npz')
        p = d['points'][:, :3]
        residual = d['residual']
        corner = d['is_corner']
        low = (residual > -.4) & (residual < .9)
        fig, axes = plt.subplots(4, 3, figsize=(17, 15))
        cuts = [('x', v) for v in [-76, -70, -65, -62, -59, -57, -55, -53]]
        cuts += [('y', v) for v in [140, 136, 132, 128]]
        for ax, (axis, v) in zip(axes.ravel(), cuts):
            t = time.monotonic()
            k = 0 if axis == 'x' else 1
            xk = 1-k
            ids = np.flatnonzero(low & (abs(p[:, k]-v) < .3))
            ci = ids[corner[ids]]; si = ids[~corner[ids]]
            b = si[d['labels'][si] == 2]; r = si[d['labels'][si] != 2]
            ax.scatter(p[r, xk], p[r, 2], s=3, c='red', alpha=.5)
            ax.scatter(p[b, xk], p[b, 2], s=3, c='blue', alpha=.5)
            ax.scatter(p[ci, xk], p[ci, 2], s=10, c='green', marker='x')
            ax.set_title('%s = %.1f m, +/-0.3 m; green CornerMap' % (axis, v))
            ax.set_xlabel('Map %s [m]' % ('Y' if k == 0 else 'X'))
            ax.set_ylabel('Z [m]'); ax.grid(alpha=.3)
            ax.set_xlim((130, 160) if k == 0 else (-72, -42))
            ax.set_ylim(-.5, 1.2)
            guard.checkpoint(time.monotonic()-t)
        fig.tight_layout()
        fig.savefig(folder / 'raw_access_curb_cuts.png', dpi=140)
        plt.close(fig)
        print('raw_access_curb_cuts.png', flush=True)


if __name__ == '__main__':
    main()

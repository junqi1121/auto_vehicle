#!/usr/bin/env python3
"""Independent raw cross-sections for the lawn false positives; no map writes."""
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
        folder = ROOT / 'outputs_lawn_boundary'
        d = np.load(folder / 'roi.npz')
        p = d['points'][:, :3]
        corner = d['is_corner']
        low = (d['residual'] > -.35) & (d['residual'] < .8)
        fig, axes = plt.subplots(5, 3, figsize=(18, 19))
        cuts = [30, 25, 20, 16, 12, 8, 4, 0, -4, -8, -12, -16, -20, -26, -32]
        for ax, v in zip(axes.ravel(), cuts):
            t = time.monotonic()
            ids = np.flatnonzero(low & (abs(p[:, 0]-v) < .45))
            ci = ids[corner[ids]]; si = ids[~corner[ids]]
            b = si[d['labels'][si] == 2]; r = si[d['labels'][si] != 2]
            ax.scatter(p[r, 1], p[r, 2], s=3, c='red', alpha=.45)
            ax.scatter(p[b, 1], p[b, 2], s=3, c='blue', alpha=.5)
            ax.scatter(p[ci, 1], p[ci, 2], s=10, c='green', marker='x')
            road = p[si[(p[si,1]>-1)&(p[si,1]<1)],2]
            z = float(np.median(road)) if len(road) else -2.
            ax.set_title('X = %.1f m +/-0.45; green CornerMap' % v)
            ax.set_xlabel('Map Y [m], north/right = positive')
            ax.set_ylabel('raw Z [m]'); ax.grid(alpha=.3)
            ax.set_xlim(-6, 17); ax.set_ylim(z-.15,z+.65)
            guard.checkpoint(time.monotonic()-t)
        fig.tight_layout(); fig.savefig(folder / 'raw_lawn_curb_cuts.png', dpi=130)
        plt.close(fig)
        print('raw_lawn_curb_cuts.png', flush=True)


if __name__ == '__main__':
    main()

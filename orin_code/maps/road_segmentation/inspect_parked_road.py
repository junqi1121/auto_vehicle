#!/usr/bin/env python3
"""Bounded raw-map inspection at the user's parked-car road location."""
from workspace_runtime import activate
ROOT = activate()
import json
import logging
import time
from resource_guard import ResourceGuard


def main():
    out = ROOT/'outputs_parked_road'; out.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd
        source = read_pcd(ROOT/'pcd2/GlobalMap.pcd')
        points = source.view('<f4').reshape(-1, 4)
        corner_count = len(read_pcd(ROOT/'pcd2/CornerMap.pcd'))
        with np.load(ROOT/'outputs_lawn_boundary/labels.npz') as cache:
            labels = cache['label']
        removed = np.load(ROOT/'outputs_road_height_clean/removal_mask.npy', mmap_mode='r')
        bounds = [-159., -130., -75., 5.]
        pieces = []
        for first in range(0, len(points), 100000):
            began = time.monotonic(); p = points[first:first+100000]
            hit = ((p[:, 0] >= bounds[0]) & (p[:, 0] <= bounds[1]) &
                   (p[:, 1] >= bounds[2]) & (p[:, 1] <= bounds[3]))
            pieces.append(first+np.flatnonzero(hit))
            guard.checkpoint(time.monotonic()-began)
        ids = np.concatenate(pieces); p = points[ids]
        records = json.loads((ROOT/'outputs_trajectory/sections.json').read_text())['records']
        records = [r for r in records if bounds[0]-10 < r['center'][0] < bounds[1]+10 and
                   bounds[2]-10 < r['center'][1] < bounds[3]+10]
        centers = np.asarray([r['center'] for r in records])
        planes = np.asarray([r['plane'] for r in records])
        f = np.asarray([r['forward'] for r in records]); l = np.asarray([r['lateral'] for r in records])
        tree = cKDTree(centers[:, :2]); _, near = tree.query(p[:, :2])
        delta = p[:, :2]-centers[near, :2]
        prediction = planes[near, 2]+np.sum(delta*f[near], axis=1)*planes[near, 0]+np.sum(delta*l[near], axis=1)*planes[near, 1]
        residual = p[:, 2]-prediction
        np.savez(out/'roi.npz', points=p, source_indices=ids, labels=labels[ids],
                 is_corner=ids < corner_count, removed_before=removed[ids], reference_z=prediction,
                 residual=residual, bounds=np.asarray(bounds))
        (out/'roi_sections.json').write_text(json.dumps(records))
        pose = dict(x=-145.79165951187207, y=-49.99116038586783, z=1.4636016161951766,
                    qx=.02282694990847719, qy=-.003771984045752915,
                    qz=.6800515277506293, qw=.7327991690076273)
        yaw = float(np.degrees(np.arctan2(2*(pose['qw']*pose['qz']+pose['qx']*pose['qy']),
                            1-2*(pose['qy']**2+pose['qz']**2))))
        (out/'reported_pose.json').write_text(json.dumps(dict(pose=pose, yaw_degrees=yaw), indent=2))
        print(json.dumps(dict(roi_points=len(ids), blue=int((labels[ids] == 2).sum()),
                             removed_before=int(removed[ids].sum()), corner=int((ids < corner_count).sum()),
                             yaw_degrees=yaw, raw_z_quantiles=np.quantile(p[:, 2], [.01, .1, .5, .9]).tolist())), flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        began = time.monotonic()
        fig, axes = plt.subplots(1, 3, figsize=(14, 14))
        views = [(~removed[ids]) & (residual > -.3) & (residual < 1.8),
                 (residual > -.3) & (residual < .5),
                 (ids < corner_count) & (residual > -.25) & (residual < .5)]
        for col, visible in enumerate(views):
            q = np.flatnonzero(visible)
            if col == 0:
                for lab, color in [(False, 'red'), (True, 'blue')]:
                    take = q[(labels[ids[q]] == 2) == lab]
                    axes[col].scatter(p[take, 0], p[take, 1], c=color, s=.5, alpha=.6, rasterized=True)
            else:
                sc = axes[col].scatter(p[q, 0], p[q, 1], c=residual[q], s=.7 if col == 1 else 3.,
                                       cmap='viridis', vmin=-.1, vmax=.3, rasterized=True)
                fig.colorbar(sc, ax=axes[col], fraction=.03)
            ax = axes[col]; ax.set_aspect('equal'); ax.set_xlim(bounds[:2]); ax.set_ylim(bounds[2:])
            ax.scatter([pose['x']], [pose['y']], marker='*', c='yellow', s=80, edgecolors='black', zorder=5)
            ax.plot(centers[:, 0], centers[:, 1], c='black', lw=.7)
            ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]'); ax.grid(alpha=.2)
        axes[0].set_title('Current cleaned map, road to +1.8 m')
        axes[1].set_title('Raw near-ground height relative to prior')
        axes[2].set_title('CornerMap low returns / height')
        fig.tight_layout(); fig.savefig(out/'roi_inspection.png', dpi=135); plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        fig, axes = plt.subplots(6, 1, figsize=(14, 15))
        for ax, y in zip(axes, [-60, -50, -40, -30, -20, -10]):
            began = time.monotonic()
            q = np.flatnonzero((np.abs(p[:, 1]-y) <= 1.2) & (residual > -.4) & (residual < 2.0))
            for road, color in [(False, 'red'), (True, 'blue')]:
                take = q[(labels[ids[q]] == 2) == road]
                ax.scatter(p[take, 0], p[take, 2], c=color, s=2, alpha=.6, rasterized=True)
            ax.set_xlim(bounds[:2]); ax.set_xlabel('Map X [m]'); ax.set_ylabel('Raw Z [m]')
            ax.set_title('Y=%.1f +/-1.2 m, full original points' % y); ax.grid(alpha=.2)
            guard.checkpoint(time.monotonic()-began)
        began=time.monotonic(); fig.tight_layout(); fig.savefig(out/'raw_cross_sections.png', dpi=135); plt.close(fig)
        guard.checkpoint(time.monotonic()-began)


if __name__ == '__main__':
    main()

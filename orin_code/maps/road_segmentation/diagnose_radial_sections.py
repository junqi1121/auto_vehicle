#!/usr/bin/env python3
"""Read-only numerical diagnosis of the north-junction radial labels."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from geometry_pipeline import profile_at
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        folder = ROOT / 'outputs_surface_continuity'
        data = np.load(folder / 'roi.npz')
        p, labels = data['points'], data['labels']
        records = json.loads((folder / 'roi_sections.json').read_text())
        if isinstance(records, dict):
            records = records['records']
        tree = cKDTree(p[:, :2])
        strip = np.zeros(len(p), bool)
        known = np.zeros(len(p), bool)
        in_height = np.zeros(len(p), bool)
        zlo = np.full(len(p), np.inf)
        zhi = np.full(len(p), -np.inf)
        min_s = np.full(len(p), np.inf)
        for r in records:
            if not r.get('valid'):
                continue
            started = time.monotonic()
            center = np.asarray(r['center'])[:2]
            left, right = r['road_left'], r['road_right']
            ix = np.asarray(tree.query_ball_point(center, max(abs(left), abs(right)) + 2.), int)
            d = p[ix, :2] - center
            f, l = np.asarray(r['forward']), np.asarray(r['lateral'])
            s = d[:, 0]*f[0] + d[:, 1]*f[1]
            u = d[:, 0]*l[0] + d[:, 1]*l[1]
            inside = (u >= right+.1) & (u <= left-.1)
            min_s[ix[inside]] = np.minimum(min_s[ix[inside]], np.abs(s[inside]))
            take = inside & (np.abs(s) <= .65)
            ix, s, u = ix[take], s[take], u[take]
            strip[ix] = True
            z = profile_at(r, u, s)
            finite = np.isfinite(z)
            known[ix[finite]] = True
            zlo[ix[finite]] = np.minimum(zlo[ix[finite]], z[finite])
            zhi[ix[finite]] = np.maximum(zhi[ix[finite]], z[finite])
            good = finite & (np.abs(p[ix, 2]-z) <= .08)
            in_height[ix[good]] = True
            guard.checkpoint(time.monotonic()-started)
        blue = p[labels == 2, :3]
        btree = cKDTree(blue[:, :2])
        local_road = np.zeros(len(p), bool)
        nearest_delta = np.full(len(p), np.nan)
        for start in range(0, len(p), 20000):
            began = time.monotonic()
            a = p[start:start+20000, :3]
            dist, near = btree.query(a[:, :2], k=12)
            # Conservative diagnostic only: local planar prediction from blue
            # neighbours; never used as final classifier or curb decision.
            xyz = blue[near]
            delta = xyz[:, :, :2]-a[:, None, :2]
            mat = np.concatenate((delta, np.ones((len(a), 12, 1))), axis=2)
            mat_t = np.swapaxes(mat, 1, 2)
            normal = mat_t @ mat
            rhs = (mat_t @ xyz[:, :, 2, None])[:, :, 0]
            normal += np.eye(3)[None, :, :]*1e-7
            coef = np.linalg.solve(normal, rhs)
            residual = np.median(np.abs(np.sum(mat*coef[:, None, :], axis=2)-xyz[:, :, 2]), axis=1)
            dz = a[:, 2]-coef[:, 2]
            nearest_delta[start:start+len(a)] = dz
            local_road[start:start+len(a)] = ((dist[:, -1] < 1.5) &
                (np.abs(dz) < .045) & (residual < .025) &
                (np.linalg.norm(coef[:, :2], axis=1) < .15))
            guard.checkpoint(time.monotonic()-began)
        region = ((p[:, 0] > -151) & (p[:, 0] < -123) &
                  (p[:, 1] > 148) & (p[:, 1] < 166))
        red = region & local_road & (labels != 2)
        conflict = known & ((zhi-zlo) > .15)
        report = {
            'meaning': 'Diagnostic lower-bound: roadlike red points are within 4.5 cm of a local plane fitted to 12 nearby blue points, all within 1.5 m; this does not certify road boundaries.',
            'core_region_bounds_xy': [-151., -123., 148., 166.],
            'roadlike_red': int(red.sum()),
            'no_strip_coverage': int((red & ~strip).sum()),
            'strip_but_missing_profile': int((red & strip & ~known).sum()),
            'profile_but_height_rejected': int((red & known & ~in_height).sum()),
            'model_conflict': int((red & in_height & conflict).sum()),
            'other': int((red & in_height & ~conflict).sum()),
            'min_longitudinal_distance_q50_q90': np.quantile(min_s[red & ~strip], [.5, .9]).tolist(),
        }
        (folder/'radial_diagnosis.json').write_text(json.dumps(report, indent=2))
        np.savez(folder/'radial_diagnosis.npz', strip=strip, known=known,
                 in_height=in_height, local_road=local_road, nearest_delta=nearest_delta,
                 min_s=min_s)
        print(json.dumps(report, indent=2), flush=True)
        began = time.monotonic()
        fig, axes = plt.subplots(1, 2, figsize=(13, 8))
        low = (p[:, 2] > .65) & (p[:, 2] < 1.75)
        for ax in axes:
            ax.scatter(p[low, 0], p[low, 1], c='silver', s=.25)
            ax.set_xlim(-153, -122); ax.set_ylim(139, 170)
            ax.set_aspect('equal'); ax.grid(alpha=.2)
        axes[0].scatter(p[low & (labels == 2), 0], p[low & (labels == 2), 1], c='blue', s=.45)
        axes[0].scatter(p[red & ~strip, 0], p[red & ~strip, 1], c='orange', s=.8)
        axes[0].set_title('Blue=current road; orange=roadlike red with no strip coverage')
        for r in records:
            if 551 <= r['index'] <= 572:
                c, l = np.asarray(r['center'])[:2], np.asarray(r['lateral'])
                a, b = c+l*r['road_right'], c+l*r['road_left']
                axes[1].plot([a[0], b[0]], [a[1], b[1]], linewidth=.7)
                axes[1].text(b[0], b[1], str(r['index']), fontsize=6)
        axes[1].set_title('Existing section centerlines fan apart around the turn')
        fig.tight_layout(); fig.savefig(folder/'radial_strip_diagnosis.png', dpi=140)
        plt.close(fig)
        guard.checkpoint(time.monotonic()-began)


if __name__ == '__main__':
    main()

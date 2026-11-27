#!/usr/bin/env python3
"""Independent diagnostic of cached semantics at the lawn/cross-path boundary."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard

def main():
    out = ROOT / 'outputs_lawn_boundary'
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        with np.load(out / 'roi.npz') as a:
            p = a['points']; ids = a['source_indices']; residual = a['residual']
            before = a['labels']; corner = a['is_corner']
        evidence = {}
        with np.load(ROOT / 'outputs/fusion_evidence.npz') as a:
            for key in ('road', 'sidewalk', 'terrain', 'observations'):
                began = time.monotonic()
                full = a[key]; evidence[key] = full[ids]; del full
                guard.checkpoint(time.monotonic() - began)
        ground = (~corner) & (residual > -.25) & (residual < .30)
        boxes = {
            'west_lawn': [-32., -17., 6., 12.],
            'north_paved_path': [-14., -7., 6., 15.],
            'east_lawn': [-5., 10., 5., 11.],
            'main_paved_corridor': [-30., 12., -.5, 2.],
        }
        stats = {}
        for name, b in boxes.items():
            m = ground & (p[:, 0] >= b[0]) & (p[:, 0] <= b[1]) & (p[:, 1] >= b[2]) & (p[:, 1] <= b[3])
            seen = m & (evidence['observations'] >= 2)
            stats[name] = dict(bounds=b, low_surf_points=int(m.sum()), current_blue=int((m & (before == 2)).sum()), observed_twice=int(seen.sum()),
                               mean_probabilities={k: float(np.mean(evidence[k][seen])) if seen.any() else None for k in ('road', 'sidewalk', 'terrain')},
                               high_probability_counts={k: int(np.sum(seen & (evidence[k] >= .65))) for k in ('road', 'sidewalk', 'terrain')})
        began = time.monotonic()
        visible = ground & (p[:, 0] < 15) & (p[:, 1] > 3)
        fig, axes = plt.subplots(2, 2, figsize=(13, 10))
        for ax, key in zip(axes.ravel(), ('road', 'sidewalk', 'terrain', 'observations')):
            vmax = 8 if key == 'observations' else 1
            sc = ax.scatter(p[visible, 0], p[visible, 1], c=evidence[key][visible], s=.6, vmin=0, vmax=vmax, cmap='viridis')
            for name, b in boxes.items():
                if name == 'main_paved_corridor':
                    continue
                ax.plot([b[0], b[1], b[1], b[0], b[0]], [b[2], b[2], b[3], b[3], b[2]], c='red', lw=1)
                ax.text(b[0], b[3] + .2, name, fontsize=7)
            ax.set_xlim(-35, 15); ax.set_ylim(3, 18); ax.set_aspect('equal'); ax.set_title('Cached image evidence: ' + key)
            ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]'); fig.colorbar(sc, ax=ax)
        fig.tight_layout(); fig.savefig(out / 'cached_semantic_path_review.png', dpi=160); plt.close(fig)
        guard.checkpoint(time.monotonic() - began)
        report = dict(stats=stats, notes=['Cached probabilities are diagnostic, not a hard veto; historical camera calibration is approximate.',
                                        'Both raw surface/curb continuity and visible paving must support preserved crossing.',
                                        'North crossing is X about [-15,-6.5], not the initially suspected [-24,-16].'],
                      cached_images_reviewed=['0012_v2_d1178601d494ba63.png', '0018_v2_d1178601d494ba63.png', '0027_v2_d1178601d494ba63.png', '0681_v2_d1178601d494ba63.png', '0693_v2_d1178601d494ba63.png'])
        (out / 'cached_semantic_path_review.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)

if __name__ == '__main__':
    main()

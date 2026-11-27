"""Independent local regression witnesses for the reviewed east access."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    output = ROOT/'outputs_east_access'
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from curved_curb_barrier import project_curved_curb
        began = time.monotonic()
        with np.load(output/'roi.npz') as archive:
            p = archive['points']; ids = archive['source_indices']
        with np.load(output/'local_surface_labels.npz') as archive:
            assert np.array_equal(ids, archive['source_index'])
            before = archive['before']; after = archive['after']
            why = archive['reason']; z = archive['predicted_z']
            inside = archive['inside']; scope = archive['scope']
        config = json.loads((ROOT/'east_access_constraint.json').read_text())
        assert np.array_equal(after != before, why > 0)
        assert np.array_equal(before[~scope], after[~scope])
        witnesses = {
            'west_main_road': ((p[:, 0] >= -73) & (p[:, 0] <= -66) &
                               (p[:, 1] >= 144) & (p[:, 1] <= 151) &
                               (p[:, 2] > 0) & (p[:, 2] < .7)),
            'south_branch_floor': ((p[:, 0] >= -55) & (p[:, 0] <= -52) &
                                   (p[:, 1] >= 129) & (p[:, 1] <= 133) &
                                   (p[:, 2] > -.3) & (p[:, 2] < .1)),
            'raised_southwest_platform': ((p[:, 0] >= -61) & (p[:, 0] <= -58) &
                                          (p[:, 1] >= 134) & (p[:, 1] <= 136.8) &
                                          (p[:, 2] > -.1) & (p[:, 2] < .35)),
        }
        report = {'witness_boxes': {}, 'unconfirmed_connection_blue': []}
        for name, mask in witnesses.items():
            old = mask & (before == 2)
            report['witness_boxes'][name] = {
                'points': int(mask.sum()), 'prior_blue': int(old.sum()),
                'preserved_prior_blue': int((old & (after == 2)).sum()),
                'after_blue': int((mask & (after == 2)).sum()),
                'added_blue': int((mask & (why == 1)).sum()),
            }
        for item in config.get('unknown_curb_connections', []):
            projection = project_curved_curb(p[:, :2], item['vertices_xy'])
            limit = config.get('uncertain_platform_review_distance_m', 2.5)
            reviewed = config.get('reviewed_uncertain_platform_connections_nonroad_right', [])
            per_link = config.get('uncertain_platform_review_distances_m')
            if item['vertices_xy'] in reviewed and per_link is not None:
                limit = per_link[reviewed.index(item['vertices_xy'])]
            mask = (scope & projection['in_range'] &
                    (projection['signed_distance'] > .2) &
                    (projection['distance'] < limit) &
                    (p[:, 2] < 1.))
            retained = mask & (after == 2)
            finite = retained & np.isfinite(z)
            report['unconfirmed_connection_blue'].append({
                'trace': item['trace'], 'length_m': item['length_m'],
                'before_blue_on_right': int((mask & (before == 2)).sum()),
                'after_blue_on_right': int(retained.sum()),
                'new_blue_on_right': int((mask & (why == 1)).sum()),
                'finite_floor_predictions': int(finite.sum()),
                'supported_above_floor_12cm': int((finite & (p[:, 2]-z > .12)).sum()),
                'note': 'Diagnostic only: unconfirmed line cannot establish ground-truth nonroad.',
            })
        added = why == 1
        report['added_points'] = int(added.sum())
        report['added_abs_height_residual_max_m'] = float(np.max(np.abs(p[added, 2]-z[added]))) if added.any() else None
        report['added_outside_footprint'] = int((added & ~inside).sum())
        report['outside_scope_labels_unchanged'] = True
        (output/'independent_local_review.json').write_text(json.dumps(report, indent=2)+'\n')
        guard.checkpoint(time.monotonic()-began)
        began = time.monotonic()
        cuts = [(136., [-62, -47]), (137., [-62, -47]), (138., [-64, -45]),
                (131., [-60, -46])]
        fig, axes = plt.subplots(len(cuts), 2, figsize=(13, 12))
        for row, (y, limits) in enumerate(cuts):
            selected = ((np.abs(p[:, 1]-y) < .25) &
                        (p[:, 0] >= limits[0]) & (p[:, 0] <= limits[1]) &
                        (p[:, 2] >= -.4) & (p[:, 2] <= .65))
            take = np.flatnonzero(selected)
            for col, lab in enumerate([before, after]):
                ax = axes[row, col]
                ax.scatter(p[take, 0], p[take, 2], s=5,
                           c=np.where(lab[take] == 2, 'blue', 'red'), alpha=.65)
                valid = take[np.isfinite(z[take])]
                ax.scatter(p[valid, 0], z[valid], s=2, c='black', alpha=.4)
                ax.set_xlim(limits); ax.set_ylim(-.4, .65); ax.grid(alpha=.2)
                ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Z [m]')
                ax.set_title(('Before' if col == 0 else 'After')+' Y=%.1f +/- 0.25m'%y)
        fig.tight_layout()
        fig.savefig(output/'independent_inner_curb_cuts.png', dpi=145)
        plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()

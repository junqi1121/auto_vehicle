#!/usr/bin/env python3
"""Independent spatial witnesses for the photographed lawn correction.

Boxes are deliberately interior scene samples, not generated from the classifier's
boundary. Existing blue pavement witnesses test regression, not completeness.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


WITNESSES = {
    'main_paving_west_extension': ('preserve', [-39.0, -35.5, 0.0, 3.0]),
    'main_paved_corridor': ('preserve', [-30.0, 29.0, -0.8, 0.8]),
    'north_crossing_core': ('preserve', [-14.0, -8.0, 7.0, 16.0]),
    'lawn_west_extension_core': ('remove', [-38.0, -35.5, 8.0, 13.0]),
    'lawn_west_core': ('remove', [-30.0, -18.0, 7.0, 10.0]),
    'lawn_middle_core': ('remove', [-4.0, 3.0, 8.0, 11.0]),
    'lawn_east_core': ('remove', [5.0, 11.0, 8.0, 10.0]),
    'lawn_near_view_core': ('remove', [11.0, 15.0, 4.5, 7.0]),
}


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        started = time.monotonic()
        out = ROOT / 'outputs_lawn_boundary'
        roi_path = out / 'roi_complete.npz'
        if not roi_path.exists():
            roi_path = out / 'roi.npz'
        roi = np.load(roi_path)
        points = roi['points']
        before = roi['labels']
        source = roi['source_indices']
        final_path = out / 'labels.npz'
        after_source = None
        after = None
        if final_path.exists():
            after = np.load(final_path)['label'][source]
            after_source = 'labels.npz'
        elif (out / 'local_labels.npz').exists():
            local = np.load(out / 'local_labels.npz')
            assert np.array_equal(local['source_index'], source)
            assert np.array_equal(local['before'], before)
            after = local['after']
            after_source = 'local_labels.npz (preview)'
        records = {}
        witness_ids = {}
        for name, (expectation, bounds) in WITNESSES.items():
            x0, x1, y0, y1 = bounds
            m = ((points[:, 0] >= x0) & (points[:, 0] <= x1) &
                 (points[:, 1] >= y0) & (points[:, 1] <= y1) & (before == 2))
            ids = np.flatnonzero(m)
            witness_ids[name] = source[ids]
            row = {'expectation': expectation, 'bounds_xy': bounds,
                   'baseline_blue_points': len(ids),
                   'first_source_indices': source[ids[:12]].tolist(),
                   'observed_z_range': ([float(points[ids, 2].min()),
                                        float(points[ids, 2].max())] if len(ids) else None)}
            if after is not None:
                row['after_blue_points'] = int((after[ids] == 2).sum())
                row['passed'] = bool(len(ids) and (
                    np.all(after[ids] == 2) if expectation == 'preserve'
                    else np.all(after[ids] != 2)))
            records[name] = row
        np.savez(out / 'independent_witness_indices.npz', **witness_ids)
        result = {'method': 'Interior boxes chosen from observed scene before final polygon; tests on original GlobalMap point indices.',
                  'limits': 'Sample-based regression checks, not full semantic ground truth. Preserve tests cover existing blue pavement, not every missing road point.',
                  'roi_cache': roi_path.name,
                  'after_source': after_source,
                  'after_available': after is not None, 'witnesses': records}
        (out / 'independent_witness_review.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)
        guard.checkpoint(time.monotonic() - started)


if __name__ == '__main__':
    main()

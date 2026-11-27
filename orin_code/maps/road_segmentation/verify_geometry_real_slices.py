"""Counterfactual semantic-input checks on two measured geometry slices.

Run only when authorized: python3 -B verify_geometry_real_slices.py
Uses saved validated sections; no model, bag replay, or geometry refitting.
"""
import copy
import json
import os
import sys
from pathlib import Path


def main():
    sys.dont_write_bytecode = True
    os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
    from workspace_runtime import activate
    root = activate()
    from resource_guard import GuardConfig, ResourceGuard
    with ResourceGuard(GuardConfig(cpu_threads=1)) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_pipeline import MapTiles, classify_original_points, profile_at
        sections_path = root/'outputs_geometry/sections.json'
        saved = json.loads(sections_path.read_text())
        source = read_pcd(root/'pcd2/GlobalMap.pcd')
        assert source.dtype.names == ('x', 'y', 'z', 'intensity') and source.dtype.itemsize == 16
        points = source.view(np.float32).reshape(-1, 4)
        spatial = MapTiles(points, 1240640, guard)
        polygons = saved.get('config', {}).get('exclusion_polygons', [])
        results = []
        for pose in (360, 501):
            guard.wait_if_busy()
            eligible = [r for r in saved['records'] if r.get('pose_index') == pose
                        and r.get('valid') and not r.get('interpolated') and r.get('selected_pair')]
            assert eligible, 'No measured validated section for pose %d' % pose
            record = eligible[0]
            center, forward, lateral = (np.asarray(record[k], dtype=float) for k in ('center', 'forward', 'lateral'))
            left, right = float(record['road_left']), float(record['road_right'])
            ids = spatial.indices(center, max(abs(left), abs(right))+2.)
            delta = points[ids, :2]-center[:2]
            s = delta[:, 0]*forward[0]+delta[:, 1]*forward[1]
            u = delta[:, 0]*lateral[0]+delta[:, 1]*lateral[1]
            keep = (np.abs(s) <= .5) & (u >= right-1.) & (u <= left+1.)
            ids, s, u = ids[keep], s[keep], u[keep]
            local = points[ids]
            reference = profile_at(record, u, s)
            interior = (u >= right+.3) & (u <= left-.3) & np.isfinite(reference)
            floor = interior & (np.abs(local[:, 2]-reference) <= .03)
            raised = np.zeros(len(local), dtype=bool)
            for side, sign in (('left', 1.), ('right', -1.)):
                edge = record['selected_pair'][side]
                outward = sign*(u-float(edge['u']))
                inner_z = (float(edge['road_z'])+float(edge['inner_slope'])*(u-float(edge['u']))
                           +float(record['plane'][0])*s)
                raised |= (outward >= .1) & (outward <= 1.) & (local[:, 2]-inner_z >= .06) & (local[:, 2]-inner_z <= .30)
            above = interior & (local[:, 2]-reference > .30)
            assert floor.any() and raised.any(), 'Slice %d lacks floor/platform witnesses' % pose
            fake = copy.deepcopy(record)
            fake.update(semantic_label='sidewalk', road_probability=0., sidewalk_probability=1.)
            fake['point_semantic_label'] = np.where(raised | above, 'road', 'sidewalk')
            fake['point_road_probability'] = (raised | above).astype(float)
            fake['point_sidewalk_probability'] = (~(raised | above)).astype(float)
            local_spatial = MapTiles(local, 0, guard)
            baseline = classify_original_points(local, local_spatial, [record], polygons, guard)
            changed = classify_original_points(local, local_spatial, [fake], polygons, guard)
            assert all(np.array_equal(a, b) for a, b in zip(baseline[:3], changed[:3]))
            assert np.all(changed[0][floor] == 2), 'Fake sidewalk changed measured floor'
            assert np.all(changed[0][raised] != 2), 'Fake road admitted raised outside platform'
            assert np.all(changed[0][above] != 2), 'Fake road admitted above-floor returns'
            results.append({'pose_index': pose, 'section_index': record['index'], 'slice_points': len(local),
                            'labels_confidence_provenance_unchanged': True,
                            'low_floor_blue_points': int(floor.sum()), 'raised_outside_red_points': int(raised.sum()),
                            'above_floor_red_points': int(above.sum()),
                            'above_floor_check': 'passed' if above.any() else 'no_above_floor_points_in_this_slice',
                            'floor_example_original_indices': ids[floor][:5].tolist(),
                            'raised_example_original_indices': ids[raised][:5].tolist()})
        report = {'status': 'passed', 'sections_signature': saved.get('signature'),
                  'interpretation': 'counterfactual input labels, not actual historical semantic mistakes or groundtruth accuracy',
                  'geometry_source': str(sections_path), 'source_map': str(root/'pcd2/GlobalMap.pcd'),
                  'raised_height_reference': 'road_z + inner_slope*(u-edge_u) + plane[0]*s',
                  'slice_longitudinal_half_m': .5, 'slices': results}
        target = root/'outputs_geometry/real_slice_counterfactual.json'
        partial = target.with_suffix('.json.partial')
        partial.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        partial.replace(target)
        print(json.dumps(report, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()

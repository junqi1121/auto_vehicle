#!/usr/bin/env python3
"""Independently audit the completed height-band artifact without rebuilding it.

Full output records, masks, and removed-height evidence are checked. A bounded
spatial sample also recomputes barycentric heights directly from saved accepted
triangles; no full-map tree, retriangulation, or model inference is performed.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def mesh_height_witnesses(mesh_path, xy, guard):
    import numpy as np
    with np.load(mesh_path, allow_pickle=False) as saved:
        vertices = saved['vertices_xyz']
        faces = saved['triangles'][saved['valid']]
    triangles = vertices[faces]
    lower = triangles[:, :, :2].min(axis=1)
    upper = triangles[:, :, :2].max(axis=1)
    result = []
    for point in xy:
        started = time.monotonic()
        take = ((lower[:, 0] <= point[0]+1.e-9) & (upper[:, 0] >= point[0]-1.e-9) &
                (lower[:, 1] <= point[1]+1.e-9) & (upper[:, 1] >= point[1]-1.e-9))
        tri = triangles[take]
        a, b = tri[:, 1, :2]-tri[:, 0, :2], tri[:, 2, :2]-tri[:, 0, :2]
        p = point-tri[:, 0, :2]
        det = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
        u = (p[:, 0]*b[:, 1]-p[:, 1]*b[:, 0])/det
        v = (a[:, 0]*p[:, 1]-a[:, 1]*p[:, 0])/det
        valid = (u >= -1.e-8) & (v >= -1.e-8) & (u+v <= 1+1.e-8)
        heights = ((1-u-v)*tri[:, 0, 2]+u*tri[:, 1, 2]+v*tri[:, 2, 2])[valid]
        assert len(heights), 'Sample has no containing accepted triangle'
        assert np.ptp(heights) <= 1.e-6, 'Saved accepted triangles give conflicting witness heights'
        result.append(float(np.median(heights)))
        guard.checkpoint(time.monotonic()-started)
    return np.asarray(result)


def main():
    out = ROOT/'outputs_road_height_clean'
    report_path = out/'report.json'
    if not report_path.exists():
        raise SystemExit('Wait for the completed height-band report before running this audit.')
    report = json.loads(report_path.read_text())
    if report.get('status') != 'completed_road_vertical_band_cleanup':
        raise SystemExit('The height-band output has not completed.')
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from road_band_surface import ReviewedRoadBoundaries
        source_path = ROOT/'outputs_lawn_boundary/GlobalMap_XYZRGB.pcd'
        source = read_pcd(source_path)
        cleaned = read_pcd(out/'GlobalMap_XYZRGB_clean.pcd')
        mapping = np.load(out/'source_indices.npy', mmap_mode='r')
        removed = np.load(out/'removed_source_indices.npy', mmap_mode='r')
        mask = np.load(out/'removal_mask.npy', mmap_mode='r')
        footprint = np.load(out/'road_footprint_mask.npy', mmap_mode='r')
        stamps = json.loads((out/'input_stamps.json').read_text())
        for name, stamp in stamps.items():
            path = ROOT/name
            assert [path.stat().st_size, path.stat().st_mtime_ns] == stamp, name
        assert source.dtype == cleaned.dtype
        assert source.dtype.names == ('x', 'y', 'z', 'rgb') and source.dtype.itemsize == 16
        assert len(cleaned) == len(mapping) == len(source)-len(removed)
        assert mask.shape == footprint.shape == (len(source),)
        assert mask.dtype == footprint.dtype == np.bool_
        with np.load(out/'removed_height_evidence.npz', allow_pickle=False) as evidence:
            evidence_ids = evidence['source_index']
            floor = evidence['local_road_z']
            delta = evidence['delta_z']
        assert np.array_equal(evidence_ids, removed)
        assert floor.shape == delta.shape == removed.shape
        assert np.isfinite(floor).all() and np.isfinite(delta).all()
        half_height = float(report['half_height_m'])
        assert np.all(np.abs(delta) <= half_height+1.e-8)
        boundaries = ReviewedRoadBoundaries(ROOT)
        for first in range(0, len(removed), 25000):
            started = time.monotonic()
            last = first+25000
            ids = removed[first:last]
            xyz = source[ids].view('<f4').reshape(-1, 4)[:, :3]
            assert np.array_equal(xyz[:, 2]-floor[first:last], delta[first:last])
            assert not boundaries.excluded(xyz[:, :2]).any()
            assert footprint[ids].all() and mask[ids].all()
            assert np.all(source['rgb'][ids].view('<u4') == 0xff0000)
            guard.checkpoint(time.monotonic()-started)

        output_offset = removed_offset = blue_count = 0
        retained_road_red = []
        for first in range(0, len(source), 100000):
            started = time.monotonic()
            last = min(first+100000, len(source))
            selected = mask[first:last]
            retained_ids = np.flatnonzero(~selected)+first
            deleted_ids = np.flatnonzero(selected)+first
            output_last = output_offset+len(retained_ids)
            removed_last = removed_offset+len(deleted_ids)
            assert np.array_equal(mapping[output_offset:output_last], retained_ids)
            assert np.array_equal(removed[removed_offset:removed_last], deleted_ids)
            assert np.array_equal(cleaned[output_offset:output_last].view('<u4'), source[retained_ids].view('<u4'))
            packed = source['rgb'][first:last].view('<u4')
            assert np.all((packed == 255) | (packed == 0xff0000))
            assert not np.any(selected & (packed == 255))
            blue_count += int((packed == 255).sum())
            eligible = np.flatnonzero(footprint[first:last] & ~selected & (packed == 0xff0000))+first
            if len(eligible):
                retained_road_red.extend(eligible[np.linspace(0, len(eligible)-1, min(3, len(eligible)), dtype=int)].tolist())
            output_offset, removed_offset = output_last, removed_last
            guard.checkpoint(time.monotonic()-started)
        assert output_offset == len(cleaned) and removed_offset == len(removed)
        assert blue_count == report['classification']['blue_preserved']

        # Evaluate saved triangles directly for distributed removed points and
        # retained red points in the road XY footprint, including height tails.
        sample_positions = np.linspace(0, len(removed)-1, min(32, len(removed)), dtype=int)
        if len(removed):
            sample_positions = np.unique(np.r_[sample_positions, np.argmin(delta), np.argmax(delta)])
        removed_sample = np.asarray(removed[sample_positions], dtype=np.int64)
        retained_pool = np.unique(retained_road_red)
        retained_sample = (retained_pool[np.linspace(0, len(retained_pool)-1, min(32, len(retained_pool)), dtype=int)]
                           if len(retained_pool) else np.empty(0, dtype=np.int64))
        sample_ids = np.r_[removed_sample, retained_sample]
        sample_xyz = source[sample_ids].view('<f4').reshape(-1, 4)[:, :3]
        checked_height = mesh_height_witnesses(out/'blue_road_surface.npz', sample_xyz[:, :2], guard)
        removed_height = checked_height[:len(removed_sample)]
        np.testing.assert_allclose(removed_height, floor[sample_positions], atol=1.e-6, rtol=0)
        retained_dz = sample_xyz[len(removed_sample):, 2]-checked_height[len(removed_sample):]
        assert np.all(np.abs(retained_dz) >= half_height-1.e-7)

        witness_xy = [[-25., 8.], [-25., 0.], [-10., 10.], [-150.6, -114.],
                      [-149.8, -114.], [-132.293, 146.537], [-133., 146.5],
                      [-136., 143.8], [-60., 134.], [-62., 145.], [-52., 132.]]
        expected = [True, False, False, True, False, True, False, False, True, False, False]
        assert boundaries.excluded(witness_xy).tolist() == expected
        audit = {
            'status': 'passed', 'original_points': len(source), 'cleaned_points': len(cleaned),
            'removed_red_points': len(removed), 'preserved_blue_points': blue_count,
            'all_retained_xyzrgb_records_bitwise_checked': len(cleaned),
            'all_mapping_and_mask_entries_checked': len(source),
            'all_removed_height_evidence_checked': len(removed),
            'all_removed_xy_outside_reviewed_exclusions': True,
            'maximum_removed_absolute_delta_z_m': float(np.max(np.abs(delta))) if len(delta) else None,
            'removed_below_local_road': int((delta < 0).sum()),
            'removed_at_or_above_local_road': int((delta >= 0).sum()),
            'independently_interpolated_removed_witnesses': len(removed_sample),
            'independently_interpolated_retained_road_red_witnesses': len(retained_sample),
            'reviewed_boundary_witnesses': len(witness_xy),
            'original_input_stamps_unchanged': True,
            'scope': 'All file rows and all removed-height evidence checked; independent saved-triangle interpolation is sampled, not a second whole-map classification.',
        }
        (out/'independent_height_review.json').write_text(json.dumps(audit, indent=2)+'\n')
        print(json.dumps(audit, indent=2))


if __name__ == '__main__':
    main()

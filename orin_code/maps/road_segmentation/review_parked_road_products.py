#!/usr/bin/env python3
"""Verify measured-map provenance and the separately inferred parking surface."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def header(path):
    values = {}
    with path.open('rb') as stream:
        for _ in range(100):
            fields = stream.readline().decode('ascii').strip().split()
            if fields and not fields[0].startswith('#'):
                values[fields[0]] = fields[1:]
            if fields and fields[0] == 'DATA':
                return values, stream.tell()
    raise ValueError('Missing bounded PCD header')


def check_pcd(path, points):
    h, start = header(path)
    assert h['FIELDS'] == ['x', 'y', 'z', 'rgb']
    assert h['DATA'] == ['binary']
    assert h['SIZE'] == ['4']*4 and h['TYPE'] == ['F']*4 and h['COUNT'] == ['1']*4
    assert int(h['POINTS'][0]) == len(points)
    assert int(h['WIDTH'][0])*int(h['HEIGHT'][0]) == len(points)
    assert path.stat().st_size == start+16*len(points)


def independent_floor(xy, stations, coefficients, cfg):
    """Evaluate the saved local polynomial directly, without fitting again."""
    import numpy as np
    center = .5*(np.polyval(cfg['left_x_from_y'], xy[:, 1])+np.polyval(cfg['right_x_from_y'], xy[:, 1]))
    u = xy[:, 0]-center
    left = np.clip(np.searchsorted(stations, xy[:, 1], side='right')-1, 0, len(stations)-2)
    right = left+1
    fraction = np.clip((xy[:, 1]-stations[left])/(stations[right]-stations[left]), 0, 1)
    height = []
    for index in (left, right):
        dy = xy[:, 1]-stations[index]
        c = coefficients[index]
        height.append(c[:, 0]+c[:, 1]*u+c[:, 2]*dy+c[:, 3]*u*u+c[:, 4]*u*dy)
    return height[0]*(1-fraction)+height[1]*fraction


def inside(xy, cfg):
    import numpy as np
    return ((xy[:, 1] >= cfg['y_range'][0]) & (xy[:, 1] <= cfg['y_range'][1]) &
            (xy[:, 0] >= np.polyval(cfg['left_x_from_y'], xy[:, 1])+cfg['curb_inset_m']) &
            (xy[:, 0] <= np.polyval(cfg['right_x_from_y'], xy[:, 1])-cfg['curb_inset_m']))


def main():
    out = ROOT/'outputs_parked_road'
    report = json.loads((out/'report.json').read_text())
    assert report['status'] == 'completed_straight_road_occlusion_recovery'
    cfg = report['config']
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd
        stamps = json.loads((out/'export_input_stamps.json').read_text())
        def verify_stamps():
            for name, stamp in stamps.items():
                path = ROOT/name
                assert [path.stat().st_size, path.stat().st_mtime_ns] == stamp, name
        verify_stamps()
        original = read_pcd(ROOT/'pcd2/GlobalMap.pcd')
        old = read_pcd(ROOT/'outputs_lawn_boundary/GlobalMap_XYZRGB.pcd')
        full = read_pcd(out/'full/GlobalMap_XYZRGB.pcd')
        clean = read_pcd(out/'GlobalMap_XYZRGB_clean.pcd')
        inferred = read_pcd(out/'Inferred_Road_Surface.pcd')
        for path, data in [(out/'full/GlobalMap_XYZRGB.pcd', full),
                           (out/'GlobalMap_XYZRGB_clean.pcd', clean),
                           (out/'Inferred_Road_Surface.pcd', inferred)]:
            check_pcd(path, data)
        assert len(original) == len(old) == len(full) == report['original_points']
        mask = np.load(out/'removal_mask.npy', mmap_mode='r')
        old_mask = np.load(ROOT/'outputs_road_height_clean/removal_mask.npy', mmap_mode='r')
        mapping = np.load(out/'source_indices.npy', mmap_mode='r')
        removed = np.load(out/'removed_source_indices.npy', mmap_mode='r')
        with np.load(out/'full/labels.npz', allow_pickle=False) as a:
            full_labels = a['label']
        with np.load(out/'labels.npz', allow_pickle=False) as a:
            clean_labels = a['label']
        with np.load(out/'local_decisions.npz', allow_pickle=False) as a:
            local_ids = a['source_indices']
            expected_changed = local_ids[a['after'] != a['before']]
        assert mask.shape == old_mask.shape == (len(full),)
        assert len(mapping) == len(clean) == len(clean_labels)
        assert len(full_labels) == len(full)
        assert len(clean)+len(removed) == len(full)
        output_offset = removed_offset = old_blue_count = new_blue_count = 0
        changed_ids = []; restored_ids = []; extra_removed_ids = []; local_blue = []
        roi_bounds = [-159., -130., -75., 5.]
        for first in range(0, len(full), 100000):
            started = time.monotonic()
            last = min(first+100000, len(full))
            raw = original[first:last].view('<u4').reshape(-1, 4)
            old_bits = old[first:last].view('<u4').reshape(-1, 4)
            new_bits = full[first:last].view('<u4').reshape(-1, 4)
            assert np.array_equal(new_bits[:, :3], raw[:, :3])
            assert np.array_equal(old_bits[:, :3], raw[:, :3])
            changed = new_bits[:, 3] != old_bits[:, 3]
            p = full[first:last].view('<f4').reshape(-1, 4)
            scoped = inside(p[:, :2], cfg)
            assert not np.any(changed & ~scoped)
            assert np.all(old_bits[changed, 3] == 0xff0000)
            assert np.all(new_bits[changed, 3] == 255)
            assert np.all(new_bits[old_bits[:, 3] == 255, 3] == 255)
            assert np.all((new_bits[:, 3] == 255) | (new_bits[:, 3] == 0xff0000))
            assert np.array_equal(new_bits[:, 3], np.where(full_labels[first:last] == 2, 255, 0xff0000))
            changed_ids.append(np.flatnonzero(changed)+first)
            old_blue_count += int((old_bits[:, 3] == 255).sum())
            new_blue_count += int((new_bits[:, 3] == 255).sum())
            current_remove = mask[first:last]
            former_remove = old_mask[first:last]
            assert not np.any(current_remove & (new_bits[:, 3] == 255))
            assert not np.any((current_remove != former_remove) & ~scoped)
            assert np.all(changed[former_remove & ~current_remove])
            restored_ids.append(np.flatnonzero(former_remove & ~current_remove)+first)
            extra_removed_ids.append(np.flatnonzero(current_remove & ~former_remove)+first)
            keep_ids = np.flatnonzero(~current_remove)+first
            drop_ids = np.flatnonzero(current_remove)+first
            out_last = output_offset+len(keep_ids)
            drop_last = removed_offset+len(drop_ids)
            assert np.array_equal(mapping[output_offset:out_last], keep_ids)
            assert np.array_equal(removed[removed_offset:drop_last], drop_ids)
            assert np.array_equal(clean[output_offset:out_last].view('<u4'), full[keep_ids].view('<u4'))
            assert np.array_equal(clean_labels[output_offset:out_last], full_labels[keep_ids])
            output_offset, removed_offset = out_last, drop_last
            # A bounded local blue set is sufficient for nearest-distance
            # checks: the outside ROI boundary lies much farther away.
            in_roi = ((p[:, 0] >= roi_bounds[0]) & (p[:, 0] <= roi_bounds[1]) &
                      (p[:, 1] >= roi_bounds[2]) & (p[:, 1] <= roi_bounds[3]))
            local_blue.append(p[in_roi & (new_bits[:, 3] == 255), :3].copy())
            guard.checkpoint(time.monotonic()-started)
        changed_ids = np.concatenate(changed_ids)
        restored_ids = np.concatenate(restored_ids)
        extra_removed_ids = np.concatenate(extra_removed_ids)
        assert np.array_equal(changed_ids, expected_changed)
        assert output_offset == len(clean) and removed_offset == len(removed)
        assert len(changed_ids) == report['measured_ground_added_blue'] == 23
        assert len(restored_ids) == report['previously_removed_ground_restored'] == 11
        assert len(extra_removed_ids) == report['additionally_removed_red'] == 1968
        assert old_blue_count == report['old_blue'] and new_blue_count == report['new_blue']

        started = time.monotonic()
        ip = inferred.view('<f4').reshape(-1, 4)[:, :3]
        assert len(ip) == report['inference']['inferred_points']
        assert np.all(inferred['rgb'].view('<u4') == 0x00ffff)
        assert np.isfinite(ip).all() and inside(ip[:, :2], cfg).all()
        with np.load(out/'inferred_road_provenance.npz', allow_pickle=False) as a:
            assert np.array_equal(a['xyz'].view('<u4'), ip.view('<u4'))
            assert a['source_index'].shape == (len(ip),) and np.all(a['source_index'] == -1)
            assert a['is_inferred'].shape == (len(ip),) and a['is_inferred'].all()
            saved_distance = a['nearest_measured_blue_xy_m']
        with np.load(out/'road_model.npz', allow_pickle=False) as a:
            stations = a['stations']; coefficients = a['coefficients']
        predicted = independent_floor(ip[:, :2].astype(float), stations, coefficients, cfg)
        model_error = np.abs(ip[:, 2]-predicted)
        assert np.max(model_error) < 2.e-5
        nearest, _ = cKDTree(np.concatenate(local_blue)[:, :2]).query(ip[:, :2])
        outside_distance = np.min(np.column_stack((ip[:, 0]-roi_bounds[0], roi_bounds[1]-ip[:, 0],
                                                  ip[:, 1]-roi_bounds[2], roi_bounds[3]-ip[:, 1])), axis=1)
        assert np.all(nearest < outside_distance)
        assert np.all(nearest > cfg['inference_measured_distance_m'])
        np.testing.assert_allclose(nearest, saved_distance, rtol=0, atol=1.e-12)
        guard.checkpoint(time.monotonic()-started)

        started = time.monotonic()
        with (out/'Inferred_Road_Model.ply').open() as stream:
            first_line = stream.readline().strip(); assert first_line == 'ply'
            vertex_count = face_count = None; explicitly_inferred = False
            while True:
                line = stream.readline().strip()
                assert line
                if line.startswith('comment') and 'INFERRED' in line:
                    explicitly_inferred = True
                if line.startswith('element vertex '):
                    vertex_count = int(line.split()[-1])
                if line.startswith('element face '):
                    face_count = int(line.split()[-1])
                if line == 'end_header':
                    break
            vertices = np.asarray([[float(v) for v in stream.readline().split()] for _ in range(vertex_count)])
            faces = np.asarray([[int(v) for v in stream.readline().split()] for _ in range(face_count)])
            assert not stream.read().strip()
        assert explicitly_inferred and inside(vertices[:, :2], cfg).all()
        assert vertex_count == report['inference']['mesh_vertices'] == 7006
        assert face_count == report['inference']['mesh_faces'] == 13500
        assert faces.shape == (face_count, 4) and np.all(faces[:, 0] == 3)
        assert faces[:, 1:].min() >= 0 and faces[:, 1:].max() < vertex_count
        assert np.max(np.abs(vertices[:, 2]-independent_floor(vertices[:, :2], stations, coefficients, cfg))) < 2.e-6
        guard.checkpoint(time.monotonic()-started)
        verify_stamps()
        result = {
            'status': 'passed', 'all_full_original_xyz_records_checked': len(full),
            'all_clean_xyzrgb_records_checked': len(clean), 'all_original_old_blue_preserved': old_blue_count,
            'new_measured_blue': new_blue_count, 'only_original_red_to_blue_changes': len(changed_ids),
            'original_points_restored_from_previous_cleanup': len(restored_ids),
            'additional_original_red_points_removed': len(extra_removed_ids),
            'all_changes_outside_finite_corridor': 0,
            'measured_map_is_original_indexed_subset_with_no_synthetic_points': True,
            'separate_inferred_points': len(ip), 'inferred_rgb': [0, 255, 255],
            'inferred_original_source_indices_all_minus_one': True,
            'all_inferred_inside_confirmed_road_footprint': True,
            'maximum_inferred_surface_error_m': float(model_error.max()),
            'minimum_inferred_to_any_measured_blue_xy_distance_m': float(nearest.min()),
            'inferred_mesh_nodes': vertex_count, 'inferred_mesh_faces': face_count,
            'historical_input_stamps_unchanged': True,
            'method': 'Full bounded record/index/mask comparison; separate inferred-layer geometry, color, provenance and mesh verification.',
        }
        (out/'independent_product_review.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Export measured cleanup and separately traceable inferred road/curb points."""
from workspace_runtime import activate
ROOT = activate()
import datetime
import json
import resource
import time
from resource_guard import ResourceGuard


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False)+'\n')


def records(xyz, color):
    import numpy as np
    result = np.empty(len(xyz), dtype=[(n, '<f4') for n in ('x', 'y', 'z', 'rgb')])
    for axis, name in enumerate(('x', 'y', 'z')):
        result[name] = xyz[:, axis]
    result['rgb'].view('<u4')[:] = color
    return result


def write_layer(path, record):
    import numpy as np
    from geometry_products import _header
    from pcd_io import read_pcd
    partial = path.with_suffix('.pcd.partial')
    with partial.open('wb') as stream:
        stream.write(_header(len(record)))
        record.tofile(stream)
    actual = read_pcd(partial)
    assert np.array_equal(actual.view('<u4'), record.view('<u4'))
    del actual
    partial.replace(path)


def combined_product(out, measured, inferred_parts, guard):
    import numpy as np
    from geometry_products import _header, _payload_offset
    from pcd_io import read_pcd
    path = out/'GlobalMap_XYZRGB_completed.pcd'
    partial = path.with_suffix('.pcd.partial')
    total = len(measured)+sum(len(part[1]) for part in inferred_parts)
    index_path = out/'completed_source_indices.npy'
    origin_path = out/'completed_origin.npy'
    index_tmp = index_path.with_suffix('.npy.partial')
    origin_tmp = origin_path.with_suffix('.npy.partial')
    index = np.lib.format.open_memmap(index_tmp, mode='w+', dtype='<i8', shape=(total,))
    origin = np.lib.format.open_memmap(origin_tmp, mode='w+', dtype='u1', shape=(total,))
    measured_ids = np.load(out/'source_indices.npy', mmap_mode='r')
    layout = [dict(origin=0, kind='measured', start=0, stop=len(measured), file='GlobalMap_XYZRGB_clean.pcd')]
    with partial.open('wb') as stream:
        stream.write(_header(total))
        for first in range(0, len(measured), 100000):
            began = time.monotonic(); last = min(first+100000, len(measured))
            measured[first:last].tofile(stream)
            index[first:last] = measured_ids[first:last]; origin[first:last] = 0
            guard.checkpoint(time.monotonic()-began)
        offset = len(measured)
        for code, record, name in inferred_parts:
            record.tofile(stream); stop = offset+len(record)
            index[offset:stop] = -1; origin[offset:stop] = code
            layout.append(dict(origin=code, kind=name, start=offset, stop=stop))
            offset = stop
    index.flush(); origin.flush()
    actual = read_pcd(partial)
    assert actual.dtype == measured.dtype and len(actual) == total
    assert partial.stat().st_size == _payload_offset(partial)+16*total
    for first in range(0, len(measured), 100000):
        began = time.monotonic(); last = min(first+100000, len(measured))
        assert np.array_equal(actual[first:last].view('<u4'), measured[first:last].view('<u4'))
        assert np.array_equal(index[first:last], measured_ids[first:last])
        assert np.all(origin[first:last] == 0)
        guard.checkpoint(time.monotonic()-began)
    offset = len(measured)
    for code, record, name in inferred_parts:
        stop = offset+len(record)
        assert np.array_equal(actual[offset:stop].view('<u4'), record.view('<u4'))
        assert np.all(index[offset:stop] == -1) and np.all(origin[offset:stop] == code)
        offset = stop
    assert offset == total
    del actual, index, origin
    index_tmp.replace(index_path); origin_tmp.replace(origin_path); partial.replace(path)
    report = dict(status='passed', points=total, measured_prefix_points=len(measured),
                  measured_prefix_xyzrgb_bitwise_unchanged=True, fields=['x','y','z','rgb'],
                  inferred_source_index=-1, origin_index='completed_origin.npy',
                  source_index='completed_source_indices.npy', layout=layout,
                  interpretation='Viewer composite: inferred road blue, inferred curb red. Use separate layers to distinguish evidence.')
    dump(out/'completed_verification.json', report)
    return report


def main():
    out = ROOT/'outputs_vehicle_completion'; full = out/'full'; full.mkdir(exist_ok=True)
    baseline = ROOT/'outputs_parked_road/full'
    old_clean = ROOT/'outputs_vehicle_remnant_clean'
    started = time.monotonic()
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_products import _write_and_verify
        from road_cleanup_products import write_clean_subset
        from vehicle_completion_geometry import road_z, curb_x, road_patch
        config = json.loads((ROOT/'vehicle_completion_constraint.json').read_text())
        paths = [ROOT/'pcd2/GlobalMap.pcd', baseline/'GlobalMap_XYZRGB.pcd', baseline/'labels.npz',
                 old_clean/'GlobalMap_XYZRGB_clean.pcd', old_clean/'removal_mask.npy',
                 ROOT/'outputs_parked_road/Inferred_Road_Surface.pcd',
                 out/'local_decisions.npz', out/'inferred_geometry.npz',
                 ROOT/'vehicle_completion_constraint.json', ROOT/'vehicle_completion_geometry.py']
        def stamps():
            return {str(p.relative_to(ROOT)):[p.stat().st_size, p.stat().st_mtime_ns] for p in paths}
        initial = stamps(); dump(out/'export_input_stamps.json', initial)
        with np.load(out/'local_decisions.npz') as a:
            ids=a['source_indices']; before=a['before']; after=a['after']
            old_local=a['previous_remove']; remove_local=a['remove']; inside=a['inside']
        with np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz') as a:
            points=a['points']; roi_ids=a['source_indices']
        assert np.array_equal(ids, roi_ids)
        assert np.array_equal(inside, road_patch(points[:,:2], config))
        changed = before != after
        assert np.all(before[changed] != 2) and np.all(after[changed] == 2)
        assert not np.any((changed | (old_local != remove_local)) & ~inside)
        assert np.all(np.abs(points[changed,2]-road_z(points[changed,:2], config)) <= config['ground_tolerance_m'])
        original = read_pcd(paths[0])
        for axis, name in enumerate(('x','y','z')):
            assert np.array_equal(original[name][ids].view('<u4'), points[:,axis].view('<u4'))
        began = time.monotonic()
        with np.load(baseline/'labels.npz') as a:
            arrays = {k:a[k] for k in a.files}
        guard.checkpoint(time.monotonic()-began)
        assert np.array_equal(arrays['label'][ids], before)
        old_labels = arrays['label'].copy(); arrays['label'][ids] = after
        changed_ids = ids[changed]
        arrays['confidence'][changed_ids] = .8
        arrays['geometry_provenance'][changed_ids] = len(arrays['provenance_names'])
        arrays['scene_kind'][changed_ids] = len(arrays['scene_names'])
        arrays['provenance_names'] = np.r_[arrays['provenance_names'], ['east_access_measured_surface_recovery']]
        arrays['scene_names'] = np.r_[arrays['scene_names'], ['reviewed_vehicle_occlusion_at_x_minus57_y124']]
        arrays['vehicle_completion_recovery'] = np.zeros(len(original), np.uint8)
        arrays['vehicle_completion_recovery'][changed_ids] = 1
        arrays['vehicle_completion_recovery_names'] = np.asarray(['unchanged','measured_ground_recovered'])
        removal = np.load(old_clean/'removal_mask.npy'); previous_removal = removal.copy()
        assert np.array_equal(removal[ids], old_local)
        removal[ids] = remove_local
        allowed_removal_changes = np.zeros(len(original), bool)
        allowed_removal_changes[ids[remove_local != old_local]] = True
        for first in range(0, len(original), 100000):
            began=time.monotonic(); last=first+100000
            assert np.array_equal(arrays['label'][first:last] != old_labels[first:last],
                                  arrays['vehicle_completion_recovery'][first:last] > 0)
            assert np.array_equal(removal[first:last] != previous_removal[first:last], allowed_removal_changes[first:last])
            assert not np.any(removal[first:last] & (arrays['label'][first:last] == 2))
            guard.checkpoint(time.monotonic()-began)
        print('Writing full original-order map and measured subset', flush=True)
        full_verification,_,_,_ = _write_and_verify(full/'GlobalMap_XYZRGB.pcd', original, arrays['label'], arrays['confidence'], guard)
        began=time.monotonic()
        with (full/'labels.npz').open('wb') as stream:
            np.savez(stream, **arrays)
        dump(full/'verification.json', full_verification)
        guard.checkpoint(time.monotonic()-began)
        colored = read_pcd(full/'GlobalMap_XYZRGB.pcd')
        clean_verification = write_clean_subset(colored, arrays['label'], removal, out, guard, full)
        print('Writing inferred road, curb and combined viewer map', flush=True)
        with np.load(out/'inferred_geometry.npz') as a:
            road=a['road']; curb=a['curb']; road_distance=a['road_distance']; curb_distance=a['curb_distance']; curb_kind=a['curb_kind']
        assert road_patch(road[:,:2],config).all()
        assert np.max(np.abs(road[:,2]-road_z(road[:,:2],config))) < 2.e-5
        assert np.all(curb[:,0] <= curb_x(curb[:,1],config)+2.e-5)
        previous = read_pcd(ROOT/'outputs_parked_road/Inferred_Road_Surface.pcd')
        prior_xyz = np.column_stack([previous[n] for n in ('x','y','z')])
        cyan = 0x00ffff; orange=0xffa500
        write_layer(out/'Inferred_Local_Road.pcd', records(road,cyan))
        write_layer(out/'Inferred_Road_Surface.pcd', records(np.vstack((prior_xyz,road)),cyan))
        write_layer(out/'Inferred_Curb.pcd', records(curb,orange))
        np.savez(out/'inferred_road_provenance.npz',
                 source_index=np.full(len(prior_xyz)+len(road),-1,np.int64),
                 is_inferred=np.ones(len(prior_xyz)+len(road),bool),
                 origin=np.r_[np.ones(len(prior_xyz),np.uint8), np.full(len(road),2,np.uint8)],
                 origin_names=np.asarray(['unused','prior_west_road','east_vehicle_road']),
                 local_nearest_measured_blue_xy_m=road_distance,
                 prior_metadata=np.asarray(str(ROOT/'outputs_parked_road/inferred_road_provenance.npz')))
        np.savez(out/'inferred_curb_provenance.npz', source_index=np.full(len(curb),-1,np.int64),
                 is_inferred=np.ones(len(curb),bool), kind=curb_kind,
                 kind_names=np.asarray(['unused','unused','vertical_face','top_cap']),
                 nearest_measured_curb_xyz_m=curb_distance,
                 top_cap_width_m=np.asarray(.10), top_cap_width_is_approximate=np.asarray(True))
        measured = read_pcd(out/'GlobalMap_XYZRGB_clean.pcd')
        composite = combined_product(out, measured,
                    [(1,records(prior_xyz,255),'prior_west_inferred_road'),
                     (2,records(road,255),'east_inferred_road'),
                     (3,records(curb,0xff0000),'east_inferred_curb')], guard)
        assert stamps() == initial
        report = dict(status='completed', local_center_xy=[-56.9,124.], config=config,
                      original_points=len(original), measured_points=len(measured),
                      measured_blue=int(np.count_nonzero(arrays['label']==2)),
                      additional_removed_red=int(np.count_nonzero(removal & ~previous_removal)),
                      restored_measured_ground=int(np.count_nonzero(previous_removal & ~removal)),
                      measured_red_to_blue=int(changed.sum()),
                      local_inferred_road_points=len(road), local_inferred_curb_points=len(curb),
                      retained_prior_inferred_road_points=len(prior_xyz), combined_points=composite['points'],
                      all_previous_blue_preserved=True, all_changes_inside_finite_road_patch=True,
                      protected_ambiguous_curb_original_indices=[8288400,8472688],
                      full_original_xyz_order_unchanged=True, historical_inputs_unchanged=True,
                      clean_verification=clean_verification,
                      elapsed_seconds=time.monotonic()-started,
                      peak_rss_gib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/(1024**2),
                      completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                      limits=['Combined viewer contains explicitly inferred points; measured-only map and inferred layers are separate.',
                              'Curb line fit maximum flank residual is 0.0632 m; top cap width 0.10 m is approximate.',
                              'Inferred static geometry is not evidence of present obstacle-free travel.',
                              'Running ROS publisher was not restarted. Reload the new completed file to display changes.'])
        dump(out/'report.json',report)
        print(json.dumps(report),flush=True)


if __name__ == '__main__':
    main()

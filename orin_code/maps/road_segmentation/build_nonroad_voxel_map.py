#!/usr/bin/env python3
"""Remove blue ROAD first, then export 0.8 m non-road voxel centroids as XYZ."""
from workspace_runtime import activate
ROOT = activate()
import json
import logging
import math
import os
from pathlib import Path
import resource
import time
from resource_guard import ResourceGuard

LEAF = .8
BATCH = 200000


def nonroad(part):
    """Existing semantic blue is ROAD; retain every other RGB classification."""
    return (part['rgb'].view('<u4') & 0xffffff) != 0x0000ff


def centroids(source, guard):
    import numpy as np
    from pcd_io import xyz_array
    from downsample_segmented_map import checkpoint
    low = np.full(3, np.iinfo(np.int64).max, np.int64)
    high = np.full(3, np.iinfo(np.int64).min, np.int64)
    road_count = 0
    colour_counts = {}
    for first in range(0, len(source), BATCH):
        began = time.monotonic()
        part = source[first:first + BATCH]
        values, counts = np.unique(part['rgb'].view('<u4'), return_counts=True)
        for colour, count in zip(values, counts):
            key = '%08x' % int(colour)
            colour_counts[key] = colour_counts.get(key, 0) + int(count)
        keep = nonroad(part)
        road_count += int(np.count_nonzero(~keep))
        xyz = xyz_array(part[keep]).astype(np.float64)
        if len(xyz):
            if not np.isfinite(xyz).all():
                raise ValueError('Non-road input contains nonfinite coordinates')
            grid = np.floor(xyz / LEAF).astype(np.int64)
            low = np.minimum(low, grid.min(axis=0))
            high = np.maximum(high, grid.max(axis=0))
        checkpoint(guard, began)
    kept_count = len(source) - road_count
    if not kept_count:
        raise ValueError('No non-road points remain')
    shape = high - low + 1
    if math.prod(int(v) for v in shape) > np.iinfo(np.int64).max:
        raise ValueError('Voxel key exceeds int64')
    print('Source=%d, removed ROAD=%d, kept non-road=%d' %
          (len(source), road_count, kept_count), flush=True)
    keys = np.empty(kept_count, np.int64)
    offset = 0
    for first in range(0, len(source), BATCH):
        began = time.monotonic()
        part = source[first:first + BATCH]
        xyz = xyz_array(part[nonroad(part)]).astype(np.float64)
        grid = np.floor(xyz / LEAF).astype(np.int64) - low
        size = len(xyz)
        keys[offset:offset + size] = (grid[:, 0] * shape[1] + grid[:, 1]) * shape[2] + grid[:, 2]
        offset += size
        checkpoint(guard, began)
    assert offset == kept_count
    began = time.monotonic()
    unique, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    del keys
    checkpoint(guard, began)
    sums = np.zeros((len(unique), 3), np.float64)
    first_source = np.full(len(unique), len(source), np.int64)
    offset = 0
    for first in range(0, len(source), BATCH):
        began = time.monotonic()
        part = source[first:first + BATCH]
        keep = nonroad(part)
        xyz = xyz_array(part[keep]).astype(np.float64)
        groups = inverse[offset:offset + len(xyz)]
        np.add.at(sums, groups, xyz)
        np.minimum.at(first_source, groups, first + np.flatnonzero(keep))
        offset += len(xyz)
        checkpoint(guard, began)
    assert offset == kept_count and int(counts.sum()) == kept_count
    assert np.all(first_source < len(source)) and np.all(nonroad(source[first_source]))
    means = sums / counts[:, None]
    grid_xyz = np.column_stack((unique // (shape[1] * shape[2]),
                                (unique // shape[2]) % shape[1], unique % shape[2])) + low
    xyz32 = means.astype('<f4')
    # Count float32 boundary-rounding effects explicitly without relocating centroids.
    rounded_grid = np.floor(xyz32.astype(np.float64) / LEAF).astype(np.int64)
    stats = dict(source_points=len(source), road_points_removed=road_count,
                 nonroad_points_before_voxel=kept_count, output_points=len(unique),
                 input_rgb_counts=colour_counts, voxel_grid_minimum=low.tolist(),
                 voxel_grid_shape=shape.tolist(),
                 float32_boundary_rounding_voxels=int(np.count_nonzero(np.any(rounded_grid != grid_xyz, axis=1))),
                 max_float32_rounding_error_m=float(np.max(np.abs(means - xyz32.astype(np.float64)))))
    support = dict(grid_xyz=grid_xyz, counts=counts, first_source_index=first_source)
    return xyz32, support, stats


def synthetic_checks():
    import numpy as np
    points = np.zeros(7, dtype=[(name, '<f4') for name in ('x', 'y', 'z', 'rgb')])
    points['x'] = [.1, .3, .7, -.1, -.3, 1.0, 1.8]
    points['rgb'].view('<u4')[:] = [0xff0000, 0xff0000, 255, 0xff0000, 0xff0000, 255, 0xff0000]
    xyz, support, stats = centroids(points, None)
    assert stats['road_points_removed'] == 2
    assert stats['nonroad_points_before_voxel'] == 5
    assert stats['output_points'] == 3
    assert np.allclose(xyz[:, 0], [-.2, .2, 1.8], atol=1e-7)
    assert support['counts'].tolist() == [2, 2, 1]
    assert support['grid_xyz'][:, 0].tolist() == [-1, 0, 2]
    return dict(road_removed_before_aggregation=True, mixed_voxel_road_does_not_move_centroid=True,
                road_only_voxel_absent=True, negative_voxel_coordinates=True,
                output_is_nonroad_centroid=True)


def main():
    logging.basicConfig(level=logging.INFO, format='%(message)s')
    began_all = time.monotonic()
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from downsample_segmented_map import digest, checkpoint
        from convert_voxel_map_xyz import header
        source_path = ROOT / 'outputs_vehicle_completion/GlobalMap_XYZRGB_clean.pcd'
        reference = Path('/home/paper/maps/SurfMap_filtered4.pcd')
        output = ROOT / 'outputs_nonroad_voxel_0p8'
        output.mkdir(exist_ok=True)
        target = output / 'GlobalMap_nonroad_XYZ_voxel_0p8.pcd'
        source_hash = digest(source_path, guard)
        reference_hash = digest(reference, guard)
        lines, expected, _ = header(reference)
        assert expected['FIELDS'] == ['x', 'y', 'z'] and expected['SIZE'] == ['4']*3
        assert expected['TYPE'] == ['F']*3 and expected['COUNT'] == ['1']*3
        assert expected['DATA'] == ['binary'] and expected['HEIGHT'] == ['1']
        source = read_pcd(source_path)
        assert source.dtype == np.dtype([(n, '<f4') for n in ('x', 'y', 'z', 'rgb')])
        _, source_header, _ = header(source_path)
        assert source_header['VIEWPOINT'] == expected['VIEWPOINT']
        tests = synthetic_checks()
        xyz, support, stats = centroids(source, guard)
        partial = target.with_suffix('.pcd.partial')
        if target.is_symlink() or partial.is_symlink():
            raise ValueError('Refusing symlink output')
        try:
            with partial.open('wb') as stream:
                for line in lines:
                    words = line.decode('ascii').split()
                    if words and words[0] in ('WIDTH', 'POINTS'):
                        line = ('%s %d\n' % (words[0], len(xyz))).encode('ascii')
                    stream.write(line)
                for first in range(0, len(xyz), BATCH):
                    began = time.monotonic()
                    xyz[first:first + BATCH].tofile(stream)
                    checkpoint(guard, began)
                stream.flush()
                os.fsync(stream.fileno())
            actual = read_pcd(partial)
            _, actual_header, offset = header(partial)
            assert actual.dtype == np.dtype([(name, '<f4') for name in ('x', 'y', 'z')])
            assert len(actual) == len(xyz)
            for key in ('VERSION', 'FIELDS', 'SIZE', 'TYPE', 'COUNT', 'HEIGHT', 'VIEWPOINT', 'DATA'):
                assert actual_header[key] == expected[key], key
            assert partial.stat().st_size == offset + len(xyz)*12
            assert np.array_equal(actual.view('<u4').reshape(-1, 3), xyz.view('<u4'))
            assert digest(source_path, guard) == source_hash
            assert digest(reference, guard) == reference_hash
            del actual
            partial.replace(target)
        finally:
            if partial.exists() and not partial.is_symlink():
                partial.unlink()
        np.savez(output / 'voxel_support.npz', **support)
        report = dict(stats, source=str(source_path), reference=str(reference), output=str(target),
            source_sha256=source_hash, reference_sha256=reference_hash, output_sha256=digest(target, guard),
            leaf_size_m=[LEAF]*3, voxel_origin_m=[0., 0., 0.], frame_coordinates='map',
            road_rule='Packed RGB channels equal (0,0,255), before any voxel aggregation',
            other_points_policy='Keep every input point not labeled blue ROAD, including uncertain red labels',
            aggregation='Arithmetic centroid of remaining non-road points in each occupied 3D voxel',
            source_is_clean_measured_map=True, completed_or_inferred_points_used=False,
            fields=['x', 'y', 'z'], types=['F']*3, sizes=[4]*3, encoding='binary',
            bytes_per_point=12, file_bytes=target.stat().st_size,
            source_unchanged=True, reference_unchanged=True, synthetic_checks=tests,
            cpu_threads=1, duty_cycle=.5, gpu_used=False,
            peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,
            elapsed_s=time.monotonic()-began_all, launch_files_changed=False)
        (output / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()

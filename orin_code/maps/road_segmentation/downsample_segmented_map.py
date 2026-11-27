#!/usr/bin/env python3
"""Semantic voxel sampling of the latest cleaned/completed viewer map.

Choose an existing point nearest each class's voxel centroid. Red and blue
are sampled independently, so kerbs do not average into purple or erase road.
The source map and full-resolution boundary remain unchanged.
"""
from workspace_runtime import activate
ROOT = activate()
import hashlib
import argparse
import json
import logging
import math
import os
import resource
import time
from resource_guard import ResourceGuard

BATCH = 250000


def checkpoint(guard, started):
    if guard is not None:
        guard.checkpoint(time.monotonic() - started)


def digest(path, guard):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        while True:
            started = time.monotonic()
            data = stream.read(4 * 1024 * 1024)
            if not data:
                break
            value.update(data)
            checkpoint(guard, started)
    return value.hexdigest()


def select_voxels(cloud, leaf=.5, guard=None, batch=BATCH):
    import numpy as np
    from pcd_io import xyz_array
    if not math.isfinite(leaf) or leaf <= 0 or not len(cloud):
        raise ValueError('Need a positive finite leaf size and nonempty cloud')
    if cloud.dtype != np.dtype([(name, '<f4') for name in ('x', 'y', 'z', 'rgb')]):
        raise ValueError('Expected standard binary float32 XYZRGB layout')
    low = np.full(3, np.iinfo(np.int64).max, np.int64)
    high = np.full(3, np.iinfo(np.int64).min, np.int64)
    source_blue = 0
    for first in range(0, len(cloud), batch):
        started = time.monotonic()
        part = cloud[first:first + batch]
        xyz = xyz_array(part).astype(np.float64)
        if not np.isfinite(xyz).all():
            raise ValueError('Source contains nonfinite XYZ')
        scaled = np.floor(xyz / leaf)
        if np.any(np.abs(scaled) >= 2**62):
            raise ValueError('Voxel coordinates exceed supported integer range')
        grid = scaled.astype(np.int64)
        low = np.minimum(low, grid.min(axis=0))
        high = np.maximum(high, grid.max(axis=0))
        rgb = part['rgb'].view('<u4')
        if not np.all((rgb == 0xff) | (rgb == 0xff0000)):
            raise ValueError('Source must contain only pure blue and pure red')
        source_blue += int(np.count_nonzero(rgb == 0xff))
        checkpoint(guard, started)
    shape = high - low + 1
    volume = math.prod(int(v) for v in shape)
    if volume * 2 > np.iinfo(np.int64).max:
        raise ValueError('Voxel indexing would overflow int64')
    keys = np.empty(len(cloud), np.int64)
    for first in range(0, len(cloud), batch):
        started = time.monotonic()
        part = cloud[first:first + batch]
        grid = np.floor(xyz_array(part).astype(np.float64) / leaf).astype(np.int64) - low
        flat = (grid[:, 0] * shape[1] + grid[:, 1]) * shape[2] + grid[:, 2]
        keys[first:first + len(part)] = 2 * flat + (part['rgb'].view('<u4') == 0xff)
        checkpoint(guard, started)
    started = time.monotonic()
    unique, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    del keys
    checkpoint(guard, started)
    print('Occupied class/voxel groups:', len(unique), flush=True)
    sums = np.zeros((len(unique), 3), np.float64)
    for first in range(0, len(cloud), batch):
        started = time.monotonic()
        xyz = xyz_array(cloud[first:first + batch]).astype(np.float64)
        np.add.at(sums, inverse[first:first + len(xyz)], xyz)
        checkpoint(guard, started)
    means = sums / counts[:, None]
    del sums
    selected = np.full(len(unique), len(cloud), np.int64)
    distance = np.full(len(unique), np.inf)
    for first in range(0, len(cloud), batch):
        started = time.monotonic()
        xyz = xyz_array(cloud[first:first + batch]).astype(np.float64)
        groups = inverse[first:first + len(xyz)]
        ids = np.arange(first, first + len(xyz), dtype=np.int64)
        dist = np.sum((xyz - means[groups])**2, axis=1)
        order = np.lexsort((ids, dist, groups))
        ordered_groups = groups[order]
        starts = np.r_[True, ordered_groups[1:] != ordered_groups[:-1]]
        candidate = order[starts]
        target = groups[candidate]
        better = ((dist[candidate] < distance[target]) |
                  ((dist[candidate] == distance[target]) & (ids[candidate] < selected[target])))
        target, candidate = target[better], candidate[better]
        distance[target], selected[target] = dist[candidate], ids[candidate]
        checkpoint(guard, started)
    assert np.all(selected < len(cloud))
    assert np.array_equal(inverse[selected], np.arange(len(unique)))
    # Source order is retained for selected representatives and provenance.
    selected.sort()
    blue_groups = int(np.count_nonzero(unique % 2))
    stats = dict(source_points=len(cloud), source_blue_points=source_blue,
                 source_red_points=len(cloud)-source_blue,
                 output_points=len(selected), output_blue_points=blue_groups,
                 output_red_points=len(selected)-blue_groups,
                 occupied_spatial_voxels=int(len(np.unique(unique // 2))),
                 occupied_class_voxels=len(unique), voxel_grid_minimum=low.tolist(),
                 voxel_grid_shape=shape.tolist(), max_centroid_distance_m=float(np.sqrt(distance.max())))
    return selected, stats


def synthetic_checks():
    import numpy as np
    points = np.zeros(8, dtype=[(name, '<f4') for name in ('x', 'y', 'z', 'rgb')])
    points['x'] = [.1, .2, .3, .1, -.1, -.6, .5, .2]
    points['rgb'].view('<u4')[:] = [255, 255, 255, 0xff0000, 255, 255, 255, 255]
    # Includes a mixed red/blue voxel, negative coordinates, a voxel face,
    # centroid selection and a duplicate-coordinate tie across batch boundaries.
    indices, stats = select_voxels(points, .5, batch=2)
    assert indices.tolist() == [1, 3, 4, 5, 6]
    assert stats['occupied_spatial_voxels'] == 4
    assert stats['occupied_class_voxels'] == 5
    coarse, coarse_stats = select_voxels(points, 1., batch=2)
    assert coarse.tolist() == [2, 3, 4]
    assert coarse_stats['occupied_class_voxels'] == 3
    return dict(mixed_colour_voxel_preserved=True, negative_coordinates=True,
                exact_voxel_face=True, original_point_nearest_centroid=True,
                cross_batch_duplicate_tie_deterministic=True,
                half_and_one_metre_resolutions=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--leaf-size', type=float, default=.5, help='Voxel side length in metres')
    parser.add_argument('--output-dir', type=str)
    parser.add_argument('--output-name', type=str)
    parser.add_argument('--purpose', choices=('map', 'visualization'), default='map')
    args = parser.parse_args()
    if not math.isfinite(args.leaf_size) or args.leaf_size <= 0:
        parser.error('--leaf-size must be positive and finite')
    tag = str(args.leaf_size).replace('.', 'p')
    output = (ROOT / (args.output_dir or ('outputs_voxel_' + tag))).resolve()
    if ROOT not in output.parents:
        parser.error('--output-dir must be a subdirectory of the workspace')
    source = ROOT / 'outputs_vehicle_completion/GlobalMap_XYZRGB_completed.pcd'
    boundary = ROOT / 'outputs_traversable_area/Road_Boundary.pcd'
    if output in (source.parent, boundary.parent):
        parser.error('--output-dir must not replace source or boundary products')
    filename = args.output_name or ('GlobalMap_XYZRGB_completed_voxel_' + tag + '.pcd')
    if not filename.endswith('.pcd') or '/' in filename or '\\' in filename:
        parser.error('--output-name must be a plain PCD filename')
    logging.basicConfig(level=logging.INFO, format='%(message)s')
    started_all = time.monotonic()
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_products import _header, _payload_offset
        output.mkdir(parents=True, exist_ok=True)
        source_hash = digest(source, guard)
        boundary_hash = digest(boundary, guard)
        test_results = synthetic_checks()
        cloud = read_pcd(source)
        print('Input points:', len(cloud), flush=True)
        selected, stats = select_voxels(cloud, args.leaf_size, guard)
        path = output / filename
        partial = path.with_suffix('.pcd.partial')
        with partial.open('wb') as stream:
            stream.write(_header(len(selected)))
            for first in range(0, len(selected), BATCH):
                started = time.monotonic()
                cloud[selected[first:first + BATCH]].tofile(stream)
                checkpoint(guard, started)
            stream.flush()
            os.fsync(stream.fileno())
        actual = read_pcd(partial)
        assert actual.dtype == cloud.dtype and len(actual) == len(selected)
        assert partial.stat().st_size == _payload_offset(partial) + len(selected) * 16
        for first in range(0, len(selected), BATCH):
            started = time.monotonic()
            assert np.array_equal(actual[first:first + BATCH].view('<u4'),
                                  cloud[selected[first:first + BATCH]].view('<u4'))
            checkpoint(guard, started)
        del actual
        assert digest(source, guard) == source_hash
        assert digest(boundary, guard) == boundary_hash
        partial.replace(path)
        np.save(output / 'completed_source_indices.npy', selected, allow_pickle=False)
        report = dict(stats, leaf_size_m=[args.leaf_size]*3, frame_id='map', purpose=args.purpose,
            method='One original point nearest centroid per RGB class per world-aligned 3D voxel',
            colour_policy='Road and non-road sampled independently; at most two points in a mixed-class voxel; no RGB averaging',
            source=str(source), source_sha256=source_hash, output=str(path),
            output_sha256=digest(path, guard), boundary=str(boundary),
            boundary_sha256=boundary_hash, boundary_unchanged=True, source_unchanged=True,
            source_indices_file='completed_source_indices.npy',
            every_output_xyzrgb_bit_identical_to_selected_source=True,
            every_input_occupied_class_voxel_represented=True,
            reduction_percent=100 * (1 - len(selected) / len(cloud)),
            input_bytes=source.stat().st_size, output_bytes=path.stat().st_size,
            cpu_threads=1, duty_cycle=.5, nice=19, gpu_used=False,
            peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
            elapsed_s=time.monotonic()-started_all, synthetic_checks=test_results)
        (output / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()

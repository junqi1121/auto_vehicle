#!/usr/bin/env python3
"""Complete the latest blue-road footprint and export all closed area limits.

No original cloud, colour, planner source, or running node is changed. All
outputs are local to outputs_traversable_area. Synthetic outline confidence is
an evidence rank, not a probability or a physical-kerb classification.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy import ndimage
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd, xyz_array
        from traversable_area_geometry import (reconstruct, trace_rings,
            signed_area, densify, cell_indices, write_xyzrgb)
        out = ROOT / 'outputs_traversable_area'; out.mkdir(exist_ok=True)
        source = ROOT / 'outputs_vehicle_completion/GlobalMap_XYZRGB_completed.pcd'
        original_stat = (source.stat().st_size, source.stat().st_mtime_ns)
        cloud = read_pcd(source)
        pieces = []
        for begin in range(0, len(cloud), 250000):
            started = time.monotonic(); part = cloud[begin:begin + 250000]
            pieces.append(xyz_array(part[part['rgb'].view(np.uint32) == 255]))
            guard.checkpoint(time.monotonic() - started)
        blue = np.concatenate(pieces)
        if not np.isfinite(blue).all():
            raise ValueError('Nonfinite blue points require explicit review')
        resolution = .20
        origin = np.floor((blue[:, :2].min(0).astype(np.float64) - 1.4) / resolution) * resolution
        size = np.ceil((blue[:, :2].max(0).astype(np.float64) + 1.4 - origin) / resolution).astype(int)
        shape = tuple(size[::-1]); cells = cell_indices(blue[:, :2], origin, resolution)
        flat = cells[:, 1] * size[0] + cells[:, 0]
        counts = np.bincount(flat, minlength=int(size.prod())).reshape(shape)
        seed = counts > 0
        zsum = np.bincount(flat, weights=blue[:, 2], minlength=int(size.prod())).reshape(shape)
        measured_height = np.divide(zsum, counts, out=np.full(shape, np.nan), where=seed)
        print('Blue points:', len(blue), 'occupied cells:', int(seed.sum()), flush=True)
        started = time.monotonic()
        distances, nearest = ndimage.distance_transform_edt(~seed, return_indices=True)
        height = measured_height[nearest[0], nearest[1]].astype(np.float32)
        guard.checkpoint(time.monotonic() - started)

        # Red points are considered only close to the local road elevation.
        # A canopy or vehicle body projected onto the road cannot punch a hole.
        red_counts = np.zeros(shape, np.uint32)
        low_red_kept = 0
        for begin in range(0, len(cloud), 150000):
            started = time.monotonic(); part = cloud[begin:begin + 150000]
            red = xyz_array(part[part['rgb'].view(np.uint32) == 0xff0000])
            ij = cell_indices(red[:, :2], origin, resolution)
            valid = ((ij[:, 0] >= 0) & (ij[:, 0] < size[0]) &
                     (ij[:, 1] >= 0) & (ij[:, 1] < size[1]))
            red, ij = red[valid], ij[valid]
            near = distances[ij[:, 1], ij[:, 0]] <= 4
            red, ij = red[near], ij[near]
            dz = red[:, 2] - height[ij[:, 1], ij[:, 0]]
            use = (dz >= -.08) & (dz <= .30)
            ij = ij[use]; low_red_kept += int(use.sum())
            np.add.at(red_counts, (ij[:, 1], ij[:, 0]), 1)
            guard.checkpoint(time.monotonic() - started)
        # Two ground-level returns are required to inhibit interpolation, but
        # measured road occupancy always wins: no blue return is discarded.
        ground_nonroad = (red_counts >= 2) & ~seed

        # Existing reviewed physical lines inhibit interpolation locally. They
        # do not replace or close the semantic area outline and cannot remove
        # blue cells if old curb estimates conflict with the latest map.
        prior_path = ROOT / 'outputs_road_boundary/boundary_segments.json'
        prior = json.loads(prior_path.read_text())
        barrier = np.zeros(shape, bool)
        conflict_samples = []
        for segment in prior['segments']:
            if not segment['planner_enabled']:
                continue
            xyz = np.asarray(segment['xyz']); ij = cell_indices(xyz[:, :2], origin, resolution)
            valid = ((ij[:, 0] >= 0) & (ij[:, 0] < size[0]) &
                     (ij[:, 1] >= 0) & (ij[:, 1] < size[1]))
            ij = ij[valid]
            barrier[ij[:, 1], ij[:, 0]] = True
            count = int(seed[ij[:, 1], ij[:, 0]].sum())
            if count:
                conflict_samples.append(dict(segment=segment['id'], blue_occupied_samples=count))
        started = time.monotonic()
        mask, fill = reconstruct(seed, barrier, ground_nonroad, radius_cells=3)
        pinhole_cells = fill & barrier
        _, filled_pinhole_count = ndimage.label(pinhole_cells)
        components, component_count = ndimage.label(mask)
        rings = trace_rings(mask)
        guard.checkpoint(time.monotonic() - started)
        support = np.zeros(shape, np.uint8); support[seed] = 1; support[fill] = 2
        height[~mask] = np.nan
        np.savez_compressed(out / 'mask.npz', mask=mask, origin=origin,
            resolution=np.float64(resolution), height=height, support=support,
            blue_count=np.minimum(counts, 65535).astype(np.uint16),
            ground_nonroad=ground_nonroad, reviewed_curb_barrier=barrier,
            component_id=components.astype(np.int32))
        tree = cKDTree(blue[:, :2])
        segments, geometries = [], {}
        for number, ring in enumerate(rings):
            started = time.monotonic()
            xy = origin + ring * resolution
            area = signed_area(xy)
            dense = densify(xy, resolution)
            d, ids = tree.query(dense, k=8)
            weights = 1.0 / np.maximum(d, .03) ** 2
            z = (weights * blue[ids, 2]).sum(1) / weights.sum(1)
            xyz = np.column_stack((dense, z)); xyz[-1] = xyz[0]
            edge = ring[1] - ring[0]; midpoint = .5 * (ring[0] + ring[1])
            interior = np.floor(midpoint + .1 * np.array([-edge[1], edge[0]])).astype(int)
            component = int(components[interior[1], interior[0]])
            is_hole = area < 0
            segment = dict(id='area_%06d' % number,
                source=str(source.relative_to(ROOT)), status='inferred',
                confidence=.65, planner_enabled=True, kind='traversable_area_limit',
                is_hole=bool(is_hole), closed=True, component_id=component,
                signed_area_m2=area, length_m=float(len(ring) - 1) * resolution,
                nearest_blue_max_m=float(d[:, 0].max()),
                height_method='inverse-distance local latest blue surface', xyz=xyz.tolist())
            segments.append(segment)
            geometries.setdefault(component, {'exterior': [], 'holes': []})[
                'holes' if is_hole else 'exterior'].append(xy.tolist())
            if number % 100 == 0:
                guard.checkpoint(time.monotonic() - started)
        features = []
        for component, ringset in sorted(geometries.items()):
            # Four-connected raster components have one exterior; diagonal
            # pinches can produce multiple exteriors in the same component.
            if len(ringset['exterior']) == 1:
                geom = dict(type='Polygon', coordinates=ringset['exterior'] + ringset['holes'])
            else:
                from matplotlib.path import Path
                polygons = [[ring] for ring in ringset['exterior']]
                for hole in ringset['holes']:
                    for polygon in polygons:
                        if Path(polygon[0]).contains_point(hole[0], radius=.0001):
                            polygon.append(hole); break
                    else:
                        raise AssertionError('Unassigned interior ring')
                geom = dict(type='MultiPolygon', coordinates=polygons)
            features.append(dict(type='Feature', properties=dict(component_id=component,
                kind='traversable_area_limit', frame_id='map'), geometry=geom))
        (out / 'Traversable_Area.geojson').write_text(json.dumps(dict(type='FeatureCollection',
            name='Local map Cartesian metres; not geographic longitude/latitude',
            features=features), separators=(',', ':')))
        metadata = dict(input=str(source.relative_to(ROOT)), resolution_m=resolution,
            origin_xy=origin.tolist(), kind='traversable_area_limit',
            semantic_scope='All blue-labelled measured and reviewed inferred road surface',
            physical_kerb_claim=False, closes_mapped_area_limits=True,
            interpolation_radius_m=.60, vehicle_inflation_added=False,
            red_canopy_projected_into_mask=False,
            known_kerbs_inhibit_only_new_interpolation=True,
            unsupported_barrier_pinhole_max_cells=3,
            unsupported_barrier_pinholes_filled=int(filled_pinhole_count),
            unsupported_barrier_pinhole_area_m2=float(pinhole_cells.sum()) * resolution ** 2,
            red_supported_holes_preserved=True,
            support_codes={'0': 'outside', '1': 'existing blue occupancy, measured or reviewed inferred',
                           '2': 'bounded local sampling completion'},
            blue_priority_conflicts=conflict_samples,
            original_map_modified=False)
        document = dict(schema_version=1, frame_id='map', segments=segments, metadata=metadata)
        (out / 'area_boundary_segments.json').write_text(json.dumps(document, separators=(',', ':')))
        xyz = np.concatenate([np.asarray(s['xyz'], np.float32) for s in segments])
        write_xyzrgb(out / 'Road_Boundary.pcd', xyz, 0x00ff00)
        coverage = mask[cells[:, 1], cells[:, 0]]
        if not coverage.all():
            raise AssertionError('An input blue point was excluded')
        assert original_stat == (source.stat().st_size, source.stat().st_mtime_ns)
        holes = [s for s in segments if s['is_hole']]
        report = dict(input_points=len(cloud), blue_points=len(blue),
            blue_points_covered=int(coverage.sum()), blue_point_coverage_fraction=float(coverage.mean()),
            resolution_m=resolution, grid_shape_yx=[int(v) for v in shape],
            seed_area_m2=float(seed.sum()) * resolution ** 2,
            completed_sampling_area_m2=float(fill.sum()) * resolution ** 2,
            total_traversable_area_m2=float(mask.sum()) * resolution ** 2,
            components=int(component_count), exterior_loops=len(segments) - len(holes),
            hole_loops=len(holes), enclosed_nonroad_hole_area_m2=-sum(s['signed_area_m2'] for s in holes),
            boundary_points=len(xyz), boundary_length_m=sum(s['length_m'] for s in segments),
            old_partial_boundary_length_m=sum(s['length_m'] for s in prior['segments'] if s['planner_enabled']),
            low_red_points_used_to_protect_nonroad=low_red_kept,
            original_pcd_unchanged=True, parameters=metadata,
            limitations=['Semantic mapped-area outline; not every edge is a physical kerb.',
                'Completeness refers to the current blue-labelled map, not unseen real roads.',
                '20 cm raster cells include up to one cell of XY discretization uncertainty.',
                'All blue components, including isolated small components, are retained.',
                'Missing road beyond bounded support remains outside the mapped traversable area.'])
        (out / 'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps({k: v for k, v in report.items() if k not in ('parameters', 'limitations')}, indent=2), flush=True)
        render(out, blue, mask, origin, resolution, segments, guard)


def render(out, blue, mask, origin, resolution, segments, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    lines = [np.asarray(s['xyz'])[:, :2] for s in segments]
    extent = [origin[0], origin[0] + mask.shape[1] * resolution,
              origin[1], origin[1] + mask.shape[0] * resolution]
    started = time.monotonic()
    fig, ax = plt.subplots(figsize=(10, 14), constrained_layout=True)
    ax.imshow(np.ma.masked_where(~mask, mask), extent=extent, origin='lower',
              cmap='Blues', vmin=0, vmax=1, interpolation='nearest', alpha=.55)
    ax.add_collection(LineCollection(lines, colors='#00aa35', linewidths=.55))
    ax.set(xlabel='Map X (m)', ylabel='Map Y (m)', aspect='equal',
           title='Complete mapped traversable area\nGreen: closed semantic limits (not all physical kerbs)')
    fig.savefig(out / 'traversable_area_overview.png', dpi=150); plt.close(fig)
    guard.checkpoint(time.monotonic() - started)
    spots = [('North-west junction', -138, 145, 22),
             ('North-east junction / vehicle repair', -57, 134, 21),
             ('Low kerb / campus lawn', 10, -1, 20),
             ('Curved island', -147, -125, 20),
             ('West parking road', -146, -50, 18),
             ('Southern connections', -60, -130, 27)]
    fig, axes = plt.subplots(2, 3, figsize=(18, 12), constrained_layout=True)
    for ax, (name, x, y, half) in zip(axes.flat, spots):
        ax.imshow(np.ma.masked_where(~mask, mask), extent=extent, origin='lower',
                  cmap='Blues', vmin=0, vmax=1, interpolation='nearest', alpha=.45)
        selection = (np.abs(blue[:, 0] - x) < half) & (np.abs(blue[:, 1] - y) < half)
        p = blue[selection]
        ax.scatter(p[::2, 0], p[::2, 1], s=.25, c='#1155cc', rasterized=True)
        ax.add_collection(LineCollection(lines, colors='#00a52d', linewidths=1.0))
        ax.set(xlim=(x-half, x+half), ylim=(y-half, y+half), aspect='equal',
               title=name, xlabel='X (m)', ylabel='Y (m)')
    fig.suptitle('All blue components retained; exterior and internal limits included', fontsize=16)
    fig.savefig(out / 'traversable_area_local_reviews.png', dpi=150); plt.close(fig)
    guard.checkpoint(time.monotonic() - started)


if __name__ == '__main__':
    main()

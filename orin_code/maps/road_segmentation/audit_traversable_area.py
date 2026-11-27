#!/usr/bin/env python3
"""Independently check complete semantic boundary topology and source coverage.

Checks exported products directly rather than importing the extraction method.
All output is confined to outputs_traversable_area; source maps are read-only.
"""
from workspace_runtime import activate
ROOT = activate()
import hashlib
import json
import math
import time
from resource_guard import ResourceGuard


def main():
    out = ROOT / 'outputs_traversable_area'
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.ndimage import label
        from pcd_io import read_pcd, xyz_array
        from road_boundary_grid import BoundaryError, BoundaryIndex, GridGeometry, overlay_cells

        document_path = out / 'area_boundary_segments.json'
        doc = json.loads(document_path.read_text())
        archive = np.load(out / 'mask.npz')
        mask = archive['mask']
        origin = archive['origin']
        resolution = float(archive['resolution'])
        height = archive['height']
        support = archive['support']
        assert mask.dtype == np.bool_ and mask.ndim == 2
        assert len(origin) == 2 and resolution == .2
        assert np.isfinite(height[mask]).all()
        assert np.all(support[~mask] == 0)
        assert np.all((support[mask] >= 1) & (support[mask] <= 2))
        assert doc['schema_version'] == 1 and doc['frame_id'] == 'map'
        segments = doc['segments']
        assert segments

        # Each directed grid-cell interface is generated independently from the
        # final mask. Exact set equality proves all exteriors and all holes are
        # traced, without inventing connectors or importing old polygon caps.
        padded = np.pad(mask, 1, mode='constant')
        expected = set()
        for adjacent, axis, ox, oy in (
            (padded[1:-1, :-2], 'v', 0, 0),
            (padded[1:-1, 2:], 'v', 1, 0),
            (padded[:-2, 1:-1], 'h', 0, 0),
            (padded[2:, 1:-1], 'h', 0, 1)):
            ys, xs = np.nonzero(mask & ~adjacent)
            expected.update((axis, int(x) + ox, int(y) + oy)
                            for x, y in zip(xs, ys))
        actual = set()
        signed_area = 0.
        boundary_length = 0.
        samples = []
        outer_count = hole_count = 0
        def inside(ix, iy):
            return 0 <= ix < mask.shape[1] and 0 <= iy < mask.shape[0] and bool(mask[iy, ix])

        for segment in segments:
            began = time.monotonic()
            assert segment['kind'] == 'traversable_area_limit'
            assert segment['status'] == 'inferred' and segment['planner_enabled'] is True
            assert segment['closed'] is True
            points = np.asarray(segment['xyz'], dtype=np.float64)
            assert len(points) >= 5 and np.isfinite(points).all()
            assert np.array_equal(points[0], points[-1]), segment['id']
            delta = np.diff(points[:, :2], axis=0)
            lengths = np.linalg.norm(delta, axis=1)
            assert np.all(lengths > 0.) and lengths.max() <= .10001
            boundary_length += float(lengths.sum())
            xy = points[:, :2] - origin
            area = .5 * np.sum(xy[:-1, 0] * xy[1:, 1] - xy[1:, 0] * xy[:-1, 1])
            assert abs(area) > 1.e-8
            assert bool(segment['is_hole']) == bool(area < 0.)
            assert abs(area - float(segment['signed_area_m2'])) < 1.e-5
            signed_area += float(area)
            outer_count += int(area > 0.)
            hole_count += int(area < 0.)
            grid_points = xy / resolution
            for a, b in zip(grid_points[:-1], grid_points[1:]):
                dx, dy = b - a
                midpoint = (a + b) * .5
                if abs(dy) < 1.e-6 and abs(dx) > 1.e-6:
                    x, y = int(math.floor(midpoint[0])), int(round(midpoint[1]))
                    assert abs(midpoint[1] - y) < 1.e-5
                    actual.add(('h', x, y))
                    assert inside(x, y if dx > 0 else y - 1)
                    assert not inside(x, y - 1 if dx > 0 else y)
                elif abs(dx) < 1.e-6 and abs(dy) > 1.e-6:
                    x, y = int(round(midpoint[0])), int(math.floor(midpoint[1]))
                    assert abs(midpoint[0] - x) < 1.e-5
                    actual.add(('v', x, y))
                    assert inside(x - 1 if dy > 0 else x, y)
                    assert not inside(x if dy > 0 else x - 1, y)
                else:
                    raise AssertionError('non-cell-interface edge in %s' % segment['id'])
            samples.append(points.astype(np.float32))
            guard.checkpoint(time.monotonic() - began)
        assert actual == expected, (len(expected - actual), len(actual - expected))
        assert abs(signed_area - np.count_nonzero(mask) * resolution ** 2) < 1.e-4
        assert abs(boundary_length - len(expected) * resolution) < 1.e-4

        pcd = read_pcd(out / 'Road_Boundary.pcd')
        assert pcd.dtype.names == ('x', 'y', 'z', 'rgb')
        expected_xyz = np.concatenate(samples)
        assert np.array_equal(xyz_array(pcd).view('<u4'), expected_xyz.view('<u4'))
        assert np.isfinite(xyz_array(pcd)).all()
        index = BoundaryIndex(doc)
        assert index.segment_count == len(segments) and index.inferred_count == len(segments)
        try:
            BoundaryIndex(doc, enable_inferred=False)
        except BoundaryError:
            inferred_disable_invalid = True
        else:
            raise AssertionError('disabled semantic policy must report no enabled boundaries')

        source_path = ROOT / 'outputs_vehicle_completion/GlobalMap_XYZRGB_completed.pcd'
        source = read_pcd(source_path)
        blue_total = blue_covered = 0
        occupied_blue = np.zeros(mask.shape, dtype=bool)
        for first in range(0, len(source), 200000):
            began = time.monotonic()
            part = source[first:first + 200000]
            blue = part[part['rgb'].view('<u4') == 255]
            xy = np.column_stack((blue['x'], blue['y'])).astype(np.float64)
            ij = np.floor((xy - origin) / resolution).astype(np.int64)
            assert ((ij[:, 0] >= 0) & (ij[:, 0] < mask.shape[1]) &
                    (ij[:, 1] >= 0) & (ij[:, 1] < mask.shape[0])).all()
            blue_total += len(blue)
            blue_covered += int(mask[ij[:, 1], ij[:, 0]].sum())
            occupied_blue[ij[:, 1], ij[:, 0]] = True
            guard.checkpoint(time.monotonic() - began)
        assert blue_total == blue_covered
        assert np.array_equal(occupied_blue, archive['blue_count'] > 0)
        assert np.array_equal(occupied_blue, support == 1)

        # Test the actual finished boundaries on six translated/rotated 20 cm
        # local grids. Only cells intersecting interfaces may change to100.
        views = [((-147., -125.), 2.0944), ((-137., 145.), 1.48),
                 ((16., -.4), 3.04), ((-56., 124.), 1.5708),
                 ((-62., 145.), -.237), ((-146., -50.), 1.496)]
        frame_results = []
        for (cx, cy), yaw in views:
            began = time.monotonic()
            c, s = math.cos(yaw), math.sin(yaw)
            grid = GridGeometry(167, 152, .2, (cx - 3.2*c + 15.2*s,
                               cy - 3.2*s - 15.2*c, 0.),
                               (0., 0., math.sin(yaw/2.), math.cos(yaw/2.)), 'map')
            raw = [-1] * (167 * 152)
            raw[500] = 100
            started = time.monotonic()
            combined, stats = overlay_cells(index, grid, raw)
            elapsed = (time.monotonic() - started) * 1000.
            assert combined[500] == 100 and raw[500] == 100
            assert all(a == b or b == 100 for a, b in zip(raw, combined))
            frame_results.append(dict(center=[cx, cy], yaw=yaw,
                                      processing_ms=elapsed, **stats))
            guard.checkpoint(time.monotonic() - began)
        _, components4 = label(mask, structure=np.array([[0,1,0],[1,1,1],[0,1,0]]))
        background, backgrounds8 = label(~padded, structure=np.ones((3,3),np.uint8))
        del background
        report = dict(
            passed=True, boundary_points=len(pcd), closed_loops=len(segments),
            exterior_loops=outer_count, interior_hole_loops=hole_count,
            road_components_4connected=int(components4),
            nonroad_holes_8connected=int(backgrounds8 - 1),
            raster_interface_edges=len(expected), missing_interface_edges=0,
            invented_edges_or_closing_caps=0,
            total_boundary_length_m=boundary_length,
            enclosed_area_m2=signed_area,
            source_map_points=len(source), source_blue_points=blue_total,
            covered_blue_points=blue_covered, blue_point_coverage_fraction=1.,
            all_points_on_exact_road_nonroad_grid_interface=True,
            boundary_pcd_exact_json_xyz_match=True,
            disabling_all_semantic_inference_reports_invalid=inferred_disable_invalid,
            grid_frames=frame_results,
            mean_overlay_ms=sum(s['processing_ms'] for s in frame_results)/len(frame_results),
            boundary_sha256=hashlib.sha256(document_path.read_bytes()).hexdigest(),
            scope='Offline exported-product and local-grid checks. Coverage means coverage of current blue labels, not independently verified physical traversability. Front-link and 5 m exclusion unchanged; no live vehicle test.')
        (out / 'independent_area_audit.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()

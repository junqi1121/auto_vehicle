#!/usr/bin/env python3
"""Separate map with ALL red returns in the blue-road +/-1.7 m band removed."""
from workspace_runtime import activate
ROOT = activate()
import argparse
import datetime
import json
import logging
import resource
import time
from resource_guard import ResourceGuard

BASELINE = ROOT/'outputs_lawn_boundary'
OUT = ROOT/'outputs_road_height_clean'


def save_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


def previews(points, labels, remove, floor, footprint, out, half_height, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    centers = [np.array([0., 1.]), np.array([-137., 149.]), np.array([-61., 143.])]
    if remove.any():
        keys, counts = np.unique(np.floor(points[remove, :2]/12).astype(int), axis=0, return_counts=True)
        for i in np.argsort(-counts):
            center = (keys[i]+.5)*12
            if all(np.linalg.norm(center-old) > 15 for old in centers):
                centers.append(center); break
    fig, axes = plt.subplots(len(centers), 2, figsize=(12, 5*len(centers)), squeeze=False)
    views = []
    for row, center in enumerate(centers):
        began = time.monotonic()
        ids = np.flatnonzero((np.abs(points[:, 0]-center[0]) <= 8) &
                             (np.abs(points[:, 1]-center[1]) <= 8))
        blue = ids[labels[ids] == 2]
        if not len(blue):
            continue
        z = float(np.median(points[blue, 2]))
        visible = ids[np.abs(points[ids, 2]-z) <= half_height+.35]
        for col in range(2):
            chosen = visible if col == 0 else visible[~remove[visible]]
            for is_blue, color, size in [(False, 'red', .5), (True, 'blue', 1.)]:
                q = chosen[(labels[chosen] == 2) == is_blue]
                axes[row, col].scatter(points[q, 0], points[q, 1], c=color, s=size, alpha=.65, rasterized=True)
            ax = axes[row, col]
            ax.set_title(('%s | removed %d' % ('Before' if col == 0 else 'After +/-%.1f m' % half_height,
                                             remove[ids].sum())), fontsize=10)
            ax.set_aspect('equal'); ax.set_xlim(center[0]-8, center[0]+8); ax.set_ylim(center[1]-8, center[1]+8)
            ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]'); ax.grid(alpha=.15)
        views.append(dict(center_xy=center.tolist(), local_removed=int(remove[ids].sum()),
                          display_z_range=[z-half_height-.35, z+half_height+.35]))
        guard.checkpoint(time.monotonic()-began)
    began = time.monotonic(); fig.tight_layout()
    fig.savefig(out/'road_band_before_after.png', dpi=135, bbox_inches='tight'); plt.close(fig)
    guard.checkpoint(time.monotonic()-began)
    # Height-relative inspection verifies that the band is vertical, follows
    # local road Z, and leaves returns beyond both limits intact.
    began = time.monotonic()
    ids = np.flatnonzero(footprint & (labels != 2))
    stride = max(1, (len(ids)+100000-1)//100000); ids = ids[::stride]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4))
    for col in range(2):
        q = ids if col == 0 else ids[~remove[ids]]
        axes[col].scatter(points[q, 0], points[q, 2]-floor[q], s=.2, c='red', alpha=.45, rasterized=True)
        for height in [-half_height, half_height]:
            axes[col].axhline(height, c='blue', lw=1.)
        axes[col].set_ylim(-3, 4); axes[col].set_xlabel('Map X [m]')
        axes[col].set_ylabel('Z - local blue road Z [m]')
        axes[col].set_title('Before: red in road XY' if col == 0 else 'After: retained red in road XY')
        axes[col].grid(alpha=.15)
    fig.tight_layout(); fig.savefig(out/'height_band_before_after.png', dpi=150); plt.close(fig)
    guard.checkpoint(time.monotonic()-began)
    return views


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--half-height', type=float, default=1.7)
    args = parser.parse_args()
    if not 0 < args.half_height < 100:
        parser.error('--half-height must be finite and between 0 and 100 metres')
    OUT.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    started = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from road_band_surface import RoadBandSurface, ReviewedRoadBoundaries, select_red_band
        from road_cleanup_products import write_clean_subset
        source_paths = [BASELINE/'GlobalMap_XYZRGB.pcd', BASELINE/'labels.npz',
                        ROOT/'road_band_surface.py', ROOT/'clean_road_height_band.py', ROOT/'road_cleanup_products.py']
        source_paths += [ROOT/(n+'_constraint.json') for n in ['lawn_boundary', 'curved_curb', 'entry_boundary',
                                                            'east_access', 'surface_continuity']]
        def stamps():
            return {str(p.relative_to(ROOT)): [p.stat().st_size, p.stat().st_mtime_ns] for p in source_paths}
        initial = stamps(); save_json(OUT/'input_stamps.json', initial)
        source = read_pcd(source_paths[0])
        assert source.dtype.names == ('x', 'y', 'z', 'rgb') and source.dtype.itemsize == 16
        assert all(source.dtype[n] == np.dtype('<f4') for n in source.dtype.names)
        points = source.view('<f4').reshape(-1, 4)
        with np.load(source_paths[1]) as cache:
            labels = cache['label']
        assert len(labels) == len(source)
        print('BUILD blue=%d source=%d' % ((labels == 2).sum(), len(points)), flush=True)
        surface = RoadBandSurface(points[labels == 2, :3], guard=guard)
        boundaries = ReviewedRoadBoundaries(ROOT)
        print('MESH '+json.dumps(surface.statistics), flush=True)
        began = time.monotonic()
        with (OUT/'blue_road_surface.npz').open('wb') as stream:
            np.savez(stream, vertices_xyz=surface.vertices, triangles=surface.triangulation.simplices,
                     valid=surface.valid)
        guard.checkpoint(time.monotonic()-began)
        remove = np.zeros(len(points), bool)
        footprint = np.zeros(len(points), bool)
        floor = np.full(len(points), np.nan)
        excluded_count = 0; mesh_count = 0; blue_excluded = 0; blue_supported = 0
        for first in range(0, len(points), 25000):
            began = time.monotonic(); last = min(first+25000, len(points))
            p = points[first:last]
            assert np.isfinite(p[:, :3]).all()
            assert np.array_equal(source['rgb'][first:last].view('<u4'), np.where(labels[first:last] == 2, 255, 0xff0000))
            z, supported = surface.query(p[:, :2]); floor[first:last] = z
            excluded = np.zeros(len(p), bool)
            selected = np.flatnonzero(supported)
            excluded[selected] = boundaries.excluded(p[selected, :2])
            footprint[first:last] = supported & ~excluded
            remove[first:last] = select_red_band(p, labels[first:last], z, supported, excluded, args.half_height)
            excluded_count += int(excluded.sum()); mesh_count += int(supported.sum())
            blue_excluded += int((excluded & (labels[first:last] == 2)).sum())
            blue_supported += int((supported & (labels[first:last] == 2)).sum())
            guard.checkpoint(time.monotonic()-began)
            if first % 1000000 == 0 or last == len(points):
                print('CLASSIFY %d/%d removed=%d' % (last, len(points), remove[:last].sum()), flush=True)
        assert not np.any(remove & (labels == 2))
        old_ids = np.load(ROOT/'outputs_road_noise_clean/removed_source_indices.npy')
        review = dict(source_points=len(points), removed_red=int(remove.sum()), blue_preserved=int((labels == 2).sum()),
                      red_in_road_xy_before=int((footprint & (labels != 2)).sum()),
                      red_in_band_after=int((footprint & (labels != 2) & ~remove &
                                             (np.abs(points[:, 2]-floor) <= args.half_height+1.e-8)).sum()),
                      excluded_by_reviewed_boundaries=excluded_count,
                      blue_supported_by_mesh=blue_supported, blue_excluded_by_xy_boundaries=blue_excluded,
                      mesh_supported_points=mesh_count,
                      old_six_point_cleanup_also_removed=int(remove[old_ids].sum()),
                      removed_below_local_road=int((remove & (points[:, 2] < floor)).sum()),
                      removed_at_or_above_local_road=int((remove & (points[:, 2] >= floor)).sum()),
                      maximum_removed_absolute_dz_m=float(np.max(np.abs(points[remove, 2]-floor[remove]))) if remove.any() else None)
        assert review['red_in_band_after'] == 0
        began = time.monotonic()
        np.save(OUT/'road_footprint_mask.npy', footprint)
        with (OUT/'removed_height_evidence.npz').open('wb') as stream:
            np.savez(stream, source_index=np.flatnonzero(remove), local_road_z=floor[remove],
                     delta_z=points[remove, 2]-floor[remove])
        save_json(OUT/'classification.json', review)
        guard.checkpoint(time.monotonic()-began)
        print('SELECT '+json.dumps(review), flush=True)
        views = previews(points, labels, remove, floor, footprint, OUT, args.half_height, guard)
        verification = write_clean_subset(source, labels, remove, OUT, guard, BASELINE)
        assert initial == stamps(), 'Source files changed while processing'
        usage = resource.getrusage(resource.RUSAGE_SELF)
        report = dict(status='completed_road_vertical_band_cleanup', half_height_m=args.half_height,
                      height_axis='map Z relative to local interpolated accepted blue road',
                      source_map=str(source_paths[0]), output_map=str(OUT/'GlobalMap_XYZRGB_clean.pcd'),
                      classification=review, surface_parameters=surface.parameters,
                      surface_statistics=surface.statistics, verification=verification, previews=views,
                      inputs_unchanged=True, elapsed_seconds=time.monotonic()-started,
                      peak_rss_gib=usage.ru_maxrss/(1024**2), cpu_seconds=usage.ru_utime+usage.ru_stime,
                      completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                      limits=['Requested geometric removal includes real objects within the road band.',
                              'No extrapolation beyond blue-road supported triangles or across reviewed XY exclusions.',
                              'Large unsupported holes, ambiguous levels and returns outside +/-1.7m remain.',
                              'Original full map and previous isolated-clean version remain separate.'])
        save_json(OUT/'report.json', report)
        print('COMPLETE '+json.dumps(verification), flush=True)


if __name__ == '__main__':
    main()

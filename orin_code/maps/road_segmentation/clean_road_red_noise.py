#!/usr/bin/env python3
"""Remove only isolated red near-floor points; export an exact ordered subset."""
from workspace_runtime import activate
ROOT = activate()
import argparse
import hashlib
import json
import logging
import resource
import time
from resource_guard import ResourceGuard
from refine_surface_continuity import save_json

BASELINE = ROOT/'outputs_lawn_boundary'
OUT = ROOT/'outputs_road_noise_clean'
HISTORY = ['curb_correction', 'surface_continuity', 'entry_boundary_correction',
           'east_access_correction', 'lawn_boundary_correction']


def analyze(points, labels, protected, cfg, guard):
    import numpy as np
    from scipy.spatial import cKDTree
    from geometry_pipeline import MapTiles
    from road_noise_filter import evaluate_candidate
    began = time.monotonic()
    blue = points[labels == 2, :3].copy()
    blue_tree = cKDTree(blue[:, :2])
    guard.checkpoint(time.monotonic()-began)
    candidates = []
    for first in range(0, len(points), 100000):
        began = time.monotonic(); last = min(first+100000, len(points))
        ids = np.flatnonzero((labels[first:last] != 2) & ~protected[first:last])+first
        distance, near = blue_tree.query(points[ids, :2], k=1,
                                         distance_upper_bound=cfg['candidate_blue_xy_distance_m'])
        valid = np.flatnonzero(np.isfinite(distance))
        valid = valid[np.abs(points[ids[valid], 2]-blue[near[valid], 2]) <= cfg['candidate_nearest_height_band_m']]
        candidates.append(ids[valid])
        guard.checkpoint(time.monotonic()-began)
    ids = np.concatenate(candidates)
    print('SCREEN candidates=%d, blue=%d, protected_red=%d' % (len(ids), len(blue), protected.sum()), flush=True)
    remove = np.zeros(len(ids), bool)
    reason_names = ['not_evaluated']
    reason = np.zeros(len(ids), np.uint8)
    residual = np.full(len(ids), np.nan)
    mad = residual.copy(); support = np.zeros(len(ids), np.int16)
    angles = residual.copy(); sectors = np.zeros(len(ids), np.uint8)
    if not len(ids):
        return ids, remove, reason, reason_names, residual, mad, support, angles, sectors
    tiles = MapTiles(points, 0, guard, tile_size=10.)
    tile_size = 6.
    keys, inverse = np.unique(np.floor(points[ids, :2]/tile_size).astype(np.int32), axis=0, return_inverse=True)
    for group, key in enumerate(keys):
        began = time.monotonic()
        positions = np.flatnonzero(inverse == group)
        center = (key+.5)*tile_size
        local_ids = tiles.indices(center, tile_size/2*2**.5+1.1)
        red_ids = local_ids[labels[local_ids] != 2]
        tree = cKDTree(points[red_ids, :3])
        k = int(cfg['maximum_other_red_neighbors'])+2
        dist, _ = tree.query(points[ids[positions], :3], k=k,
                             distance_upper_bound=cfg['red_isolation_radius_m'])
        if dist.ndim == 1:
            dist = dist[:, None]
        isolated = np.isfinite(dist).sum(axis=1)-1 <= cfg['maximum_other_red_neighbors']

        def set_reason(index, name):
            if name not in reason_names:
                reason_names.append(name)
            reason[index] = reason_names.index(name)

        for position in positions[~isolated]:
            set_reason(position, 'red_cluster')
        guard.checkpoint(time.monotonic()-began)
        began = time.monotonic()
        for iteration, position in enumerate(positions[isolated]):
            source_index = ids[position]; point = points[source_index, :3]
            distance, neighbors = blue_tree.query(point[:2], k=cfg['blue_neighbor_count'],
                                                   distance_upper_bound=cfg['blue_radius_m'])
            blue_neighbors = blue[neighbors[np.isfinite(distance)]]
            # This ball contains both the 0.25m isolation neighborhood and
            # the complete narrow 0.10..1.0m vertical-object support cylinder.
            red_near = red_ids[tree.query_ball_point(point, 1.05)]
            red_near = red_near[red_near != source_index]
            selected, why, diag = evaluate_candidate(point, blue_neighbors, points[red_near, :3], cfg)
            remove[position] = selected; set_reason(position, why)
            residual[position] = diag.get('height_residual_m', float('nan'))
            mad[position] = diag.get('plane_mad_m', float('nan'))
            support[position] = diag.get('blue_support', 0)
            angles[position] = diag.get('maximum_angular_gap_degrees', float('nan'))
            sectors[position] = diag.get('angular_sectors', 0)
            if iteration % 32 == 31:
                guard.checkpoint(time.monotonic()-began); began = time.monotonic()
        guard.checkpoint(time.monotonic()-began)
        if group % 40 == 0 or group == len(keys)-1:
            print('LOCAL tiles=%d/%d removed=%d' % (group+1, len(keys), remove.sum()), flush=True)
    return ids, remove, reason, reason_names, residual, mad, support, angles, sectors


def render_previews(points, labels, removed_ids, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    if not len(removed_ids):
        return []
    keys, counts = np.unique(np.floor(points[removed_ids, :2]/8.).astype(int), axis=0, return_counts=True)
    centers = []
    for index in np.argsort(-counts):
        center = (keys[index]+.5)*8.
        if all(np.linalg.norm(center-old) >= 12 for old in centers):
            centers.append(center)
        if len(centers) == 4:
            break
    removed = np.zeros(len(points), bool); removed[removed_ids] = True
    fig, axes = plt.subplots(len(centers), 2, figsize=(12, 5*len(centers)), squeeze=False)
    descriptions = []
    for row, center in enumerate(centers):
        began = time.monotonic(); pieces = []
        for first in range(0, len(points), 100000):
            p = points[first:first+100000]
            pieces.append(np.flatnonzero((np.abs(p[:, 0]-center[0]) <= 4.5) &
                                         (np.abs(p[:, 1]-center[1]) <= 4.5))+first)
        ids = np.concatenate(pieces)
        selected = ids[removed[ids]]
        z = float(np.median(points[selected, 2]))
        visible = ids[np.abs(points[ids, 2]-z) <= .25]
        for col, title in enumerate(['Before', 'After: only isolated red removed']):
            take = visible if col == 0 else visible[~removed[visible]]
            for blue, color, size in [(True, 'blue', 1.), (False, 'red', 3.)]:
                q = take[(labels[take] == 2) == blue]
                axes[row, col].scatter(points[q, 0], points[q, 1], c=color, s=size, alpha=.7, rasterized=True)
            if col == 0:
                axes[row, col].scatter(points[selected, 0], points[selected, 1], facecolors='none',
                                       edgecolors='darkorange', s=35, linewidths=.9, label='Selected isolated red')
                axes[row, col].legend(fontsize=7)
            ax = axes[row, col]; ax.set_aspect('equal'); ax.set_xlim(center[0]-4.5, center[0]+4.5)
            ax.set_ylim(center[1]-4.5, center[1]+4.5); ax.grid(alpha=.15)
            ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]')
            ax.set_title('%s (%d points)' % (title, len(selected)))
        descriptions.append({'center_xy': center.tolist(), 'removed_points': len(selected), 'view_z_band': [z-.25, z+.25]})
        guard.checkpoint(time.monotonic()-began)
    began = time.monotonic(); fig.tight_layout()
    fig.savefig(OUT/'noise_before_after.png', dpi=150, bbox_inches='tight'); plt.close(fig)
    guard.checkpoint(time.monotonic()-began)
    return descriptions


def write_subset(source, labels, removed_ids, protected, guard):
    import numpy as np
    from pcd_io import read_pcd
    from geometry_products import _header, _payload_offset
    removed = np.zeros(len(source), bool); removed[removed_ids] = True
    assert not np.any(removed & ((labels == 2) | protected))
    count = len(source)-len(removed_ids)
    target = OUT/'GlobalMap_XYZRGB_clean.pcd'; partial = target.with_name(target.name+'.partial')
    index_partial = OUT/'source_indices.npy.partial'
    mapping = np.lib.format.open_memmap(index_partial, mode='w+', dtype='<u4', shape=(count,))
    offset = 0
    with partial.open('wb') as stream:
        stream.write(_header(count))
        for first in range(0, len(source), 100000):
            began = time.monotonic(); last = min(first+100000, len(source))
            keep = ~removed[first:last]; chunk = source[first:last][keep]
            chunk.tofile(stream)
            mapping[offset:offset+len(chunk)] = np.flatnonzero(keep)+first
            offset += len(chunk); guard.checkpoint(time.monotonic()-began)
    mapping.flush(); assert offset == count
    actual = read_pcd(partial)
    assert actual.dtype == source.dtype and actual.dtype.names == ('x', 'y', 'z', 'rgb')
    assert len(actual) == count and partial.stat().st_size == _payload_offset(partial)+16*count
    offset = 0; blue_count = 0
    for first in range(0, len(source), 100000):
        began = time.monotonic(); last = min(first+100000, len(source))
        keep = ~removed[first:last]; expected = source[first:last][keep]
        result = actual[offset:offset+len(expected)]
        assert np.array_equal(result.view('<u4'), expected.view('<u4'))
        assert np.array_equal(mapping[offset:offset+len(expected)], np.flatnonzero(keep)+first)
        rgb = result['rgb'].view('<u4')
        assert np.all((rgb == 255) | (rgb == 0xff0000))
        blue_count += int((rgb == 255).sum()); offset += len(expected)
        guard.checkpoint(time.monotonic()-began)
    assert blue_count == int((labels == 2).sum())
    del actual; del mapping
    partial.replace(target); index_partial.replace(OUT/'source_indices.npy')
    np.save(OUT/'removal_mask.npy', removed)
    np.save(OUT/'removed_source_indices.npy', removed_ids)
    with (OUT/'labels.npz').open('wb') as stream:
        np.savez(stream, label=labels[~removed], label_names=np.asarray(['unknown_red', 'nonroad_red', 'road_blue']),
                 source_index_file=np.asarray('source_indices.npy'),
                 source_index_rule=np.asarray('Clean row -> source_indices.npy -> original GlobalMap row; no reordering'),
                 original_full_labels=np.asarray(str(BASELINE/'labels.npz')))
    verification = {'status': 'passed', 'input_points': len(source), 'output_points': count,
                    'removed_points': len(removed_ids), 'blue_points': blue_count, 'red_points': count-blue_count,
                    'all_kept_xyzrgb_bit_patterns_equal': True, 'all_retained_records_checked': count,
                    'original_order_preserved': True, 'all_blue_preserved': True,
                    'all_previous_corrected_red_preserved': True, 'colors_only_pure_red_blue': True,
                    'fields': ['x', 'y', 'z', 'rgb'], 'data': 'binary',
                    'retained_original_index_mapping': 'source_indices.npy'}
    save_json(OUT/'verification.json', verification)
    return verification


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--analyze-only', action='store_true')
    group.add_argument('--export-reviewed', action='store_true')
    args = parser.parse_args(); OUT.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    started = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from road_noise_filter import DEFAULTS
        cfg = dict(DEFAULTS)
        paths = [BASELINE/'GlobalMap_XYZRGB.pcd', BASELINE/'labels.npz',
                 ROOT/'road_noise_filter.py', ROOT/'clean_road_red_noise.py']
        def stamps():
            return {str(p.relative_to(ROOT)): [p.stat().st_size, p.stat().st_mtime_ns] for p in paths}
        initial = stamps()
        source = read_pcd(paths[0])
        assert source.dtype.names == ('x', 'y', 'z', 'rgb')
        assert all(source.dtype[n] == np.dtype('<f4') for n in source.dtype.names)
        points = source.view(np.float32).reshape(-1, 4)
        with np.load(paths[1]) as archive:
            labels = archive['label']; protected = np.zeros(len(labels), bool)
            for name in HISTORY:
                protected |= (archive[name] > 0) & (labels != 2)
        assert len(labels) == len(source)
        for first in range(0, len(source), 100000):
            began = time.monotonic(); last = first+100000
            assert np.isfinite(points[first:last, :3]).all()
            assert np.array_equal(source['rgb'][first:last].view('<u4'), np.where(labels[first:last] == 2, 255, 0xff0000))
            guard.checkpoint(time.monotonic()-began)
        if args.export_reviewed:
            assert initial == json.loads((OUT/'analysis_input_stamps.json').read_text())
            assert hashlib.sha256((OUT/'removed_source_indices.npy').read_bytes()).hexdigest() == json.loads((OUT/'analysis_hash.json').read_text())['removed_sha256']
            removed_ids = np.load(OUT/'removed_source_indices.npy')
            review = json.loads((OUT/'analysis_report.json').read_text())
        else:
            ids, remove, reasons, names, residual, mad, support, angles, sectors = analyze(points, labels, protected, cfg, guard)
            removed_ids = np.sort(ids[remove])
            np.save(OUT/'removed_source_indices.npy', removed_ids)
            with (OUT/'candidate_review.npz').open('wb') as stream:
                np.savez(stream, source_index=ids, remove=remove, decision=reasons, decision_names=np.asarray(names),
                         height_residual=residual, plane_mad=mad, blue_support=support,
                         maximum_angular_gap=angles, angular_sectors=sectors)
            views = render_previews(points, labels, removed_ids, guard)
            review = {'input_points': len(source), 'blue_points': int((labels == 2).sum()),
                      'protected_previous_red_points': int(protected.sum()), 'screened_candidates': len(ids),
                      'removed_points': len(removed_ids), 'parameters': cfg,
                      'decision_counts': {name: int((reasons == i).sum()) for i, name in enumerate(names)},
                      'removed_abs_height_quantiles_m': np.quantile(np.abs(residual[remove]), [.5, .95, 1.]).tolist() if remove.any() else [],
                      'removed_bounds_xyz': [points[removed_ids, :3].min(axis=0).tolist(), points[removed_ids, :3].max(axis=0).tolist()] if len(removed_ids) else [],
                      'previews': views, 'interpretation': 'Conservative isolated red-label cleanup; not proof that each selected return was physically erroneous.'}
            save_json(OUT/'analysis_report.json', review)
            assert initial == stamps()
            save_json(OUT/'analysis_input_stamps.json', initial)
            save_json(OUT/'analysis_hash.json', {'removed_sha256': hashlib.sha256((OUT/'removed_source_indices.npy').read_bytes()).hexdigest()})
        assert len(np.unique(removed_ids)) == len(removed_ids)
        assert np.all(labels[removed_ids] != 2) and not np.any(protected[removed_ids])
        print(json.dumps(review), flush=True)
        if args.analyze_only:
            return
        verification = write_subset(source, labels, removed_ids, protected, guard)
        assert initial == stamps()
        usage = resource.getrusage(resource.RUSAGE_SELF)
        save_json(OUT/'report.json', {'status': 'completed_separate_isolated_red_cleanup', 'baseline': str(BASELINE),
                  'analysis': review, 'verification': verification, 'baseline_files_unchanged': True,
                  'elapsed_seconds': time.monotonic()-started, 'peak_rss_gib': usage.ru_maxrss/(1024**2),
                  'cpu_seconds': usage.ru_utime+usage.ru_stime, 'timing_scope': 'This invocation only',
                  'limits': ['Conservative geometric isolation is not obstacle-ground-truth verification.',
                             'Clustered, elevated, boundary and unsupported red points remain.',
                             'Full original map and current segmentation labels are retained separately.']})
        print('COMPLETE kept=%d removed=%d blue=%d' % (verification['output_points'], len(removed_ids), verification['blue_points']), flush=True)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Render original-map points with their final red/blue geometry labels.

Run serially after refine_map_geometry.py has completed. This optional audit
does not classify points, modify input maps, or run a model. Statistics use all
points in each thin section; only the plotted points are downsampled.
"""
from workspace_runtime import activate
ROOT = activate()

import argparse
import datetime
import json
import logging
import math
from pathlib import Path
import time

from resource_guard import ResourceGuard, GuardStopped, GuardResourceExceeded


def select_sections(records, target_poses=(120, 249, 360, 501, 600)):
    """Requested route locations plus an informative section when fewer than six."""
    route = [r for r in records if not r.get('branch', False)]
    if not route:
        route = list(records)
    if not route:
        raise ValueError('sections.json contains no sections')
    chosen, used = [], set()
    for pose in target_poses:
        available = [r for r in route if id(r) not in used]
        if not available:
            break
        record = min(available, key=lambda r: abs(int(r.get('pose_index', -100000))-pose))
        chosen.append((record, 'requested pose %d' % pose))
        used.add(id(record))
    available = [r for r in records if id(r) not in used]
    if len(chosen) < 6 and available:
        gaps = [r for r in available if r.get('valid') and r.get('interpolated')]
        if gaps:
            chosen.append((gaps[len(gaps)//2], 'short-gap interpolation'))
        else:
            # A turn is measured against nearby stations of the same chain,
            # so chain/branch joins never create an artificial turn example.
            ordered = sorted(route, key=lambda r: (str(r.get('chain_id')), float(r.get('s', 0))))
            turns = []
            for before, record, after in zip(ordered[:-2], ordered[1:-1], ordered[2:]):
                if id(record) in used or not record.get('valid'):
                    continue
                if not before.get('chain_id') == record.get('chain_id') == after.get('chain_id'):
                    continue
                if float(after.get('s', 0))-float(before.get('s', 0)) > 4.:
                    continue
                f, g = before.get('forward', (1., 0.)), after.get('forward', (1., 0.))
                cosine = float(f[0])*float(g[0])+float(f[1])*float(g[1])
                angle = math.degrees(math.acos(max(-1., min(1., cosine))))
                turns.append((angle, record))
            if turns and max(t[0] for t in turns) >= 5.:
                angle, record = max(turns, key=lambda t: t[0])
                chosen.append((record, 'turn %.1f deg across neighbors' % angle))
            else:
                def support(record):
                    values = record.get('profile_support', ())
                    return sum(float(x or 0) for x in values)/max(1, len(values))
                sparse = min(available, key=support)
                chosen.append((sparse, 'sparse profile support'))
    return chosen[:max(6, len(target_poses))]


def parse_target_poses(value):
    try:
        poses = tuple(int(item.strip()) for item in value.split(','))
    except ValueError as exc:
        raise argparse.ArgumentTypeError('target poses must be comma-separated nonnegative integers') from exc
    if not poses or any(pose < 0 for pose in poses):
        raise argparse.ArgumentTypeError('target poses must be comma-separated nonnegative integers')
    if len(set(poses)) != len(poses):
        raise argparse.ArgumentTypeError('target poses must not contain duplicates')
    return poses


def _number(value, default=float('nan')):
    try:
        return float(value) if value is not None else default
    except (TypeError, ValueError):
        return default


def _inside_workspace(path):
    resolved = path.resolve()
    if resolved != ROOT and ROOT not in resolved.parents:
        raise ValueError('all output files must stay in the task workspace')
    return resolved


def _source_stamp(paths):
    return {str(path.resolve()): {'bytes': path.stat().st_size,
                                'mtime_ns': path.stat().st_mtime_ns}
            for path in paths}


def _label_counts(labels, np):
    return {'total': int(len(labels)), 'road_blue': int((labels == 2).sum()),
            'geometric_nonroad_red': int((labels == 1).sum()),
            'unknown_red': int((labels == 0).sum())}


def _comparison(new, old, np):
    if old is None:
        return None
    blue, old_blue = new == 2, old == 2
    return {'old_road_blue': int(old_blue.sum()), 'new_road_blue': int(blue.sum()),
            'both_road_blue': int((blue & old_blue).sum()),
            'newly_blue': int((blue & ~old_blue).sum()),
            'previous_blue_now_red': int((~blue & old_blue).sum()),
            'previous_removed_now_preserved': int((old == 3).sum()),
            'note': 'Old and new labels index the same original GlobalMap rows.'}


def _quantiles(values, np):
    finite = values[np.isfinite(values)]
    if not len(finite):
        return None
    return {'percentiles': [0, 5, 50, 95, 100],
            'values_m': np.percentile(finite, [0, 5, 50, 95, 100]).tolist()}


def _plot_indices(labels, limit, np):
    """Deterministic sampling, preserving a visible minority of either color."""
    if len(labels) <= limit:
        return np.arange(len(labels), dtype=np.int64)
    blue, red = np.flatnonzero(labels == 2), np.flatnonzero(labels != 2)
    # Reserve up to half for a small group; use remaining capacity for the
    # larger group. Count statistics never use these display-only samples.
    nblue = min(len(blue), max(limit//2, limit-len(red)))
    nred = min(len(red), limit-nblue)
    parts = []
    for ids, count in ((red, nred), (blue, nblue)):
        if count:
            parts.append(ids[np.linspace(0, len(ids)-1, count).astype(np.int64)])
    return np.concatenate(parts) if parts else np.empty(0, dtype=np.int64)


def extract_section(points, spatial, labels, old_labels, corner_count, record,
                    config, plot_limit, np):
    center = np.asarray(record['center'], dtype=float)
    forward = np.asarray(record['forward'], dtype=float)[:2]
    lateral = np.asarray(record.get('lateral', [-forward[1], forward[0]]), dtype=float)[:2]
    valid = bool(record.get('valid', False))
    left, right = _number(record.get('road_left')), _number(record.get('road_right'))
    valid_bounds = valid and math.isfinite(left) and math.isfinite(right) and right < left
    lo, hi = (max(-18., right-1.5), min(18., left+1.5)) if valid_bounds else (-10., 10.)
    half = .5
    radius = math.hypot(max(abs(lo), abs(hi)), half) + .001
    ids = spatial.indices(center, radius)
    delta = points[ids, :2]-center[:2]
    s = delta[:, 0]*forward[0]+delta[:, 1]*forward[1]
    u = delta[:, 0]*lateral[0]+delta[:, 1]*lateral[1]
    keep = (np.abs(s) <= half) & (u >= lo) & (u <= hi)
    ids, s, u = ids[keep], s[keep], u[keep]
    plane = np.asarray(record.get('plane', [float('nan')]*3), dtype=float)
    has_plane = plane.shape == (3,) and np.isfinite(plane).all()
    z0 = float(plane[2]) if has_plane else float(center[2])-float(config.get('trajectory_to_ground', 2.05))
    slope = float(plane[0]) if has_plane else 0.
    height = points[ids, 2].astype(float)-z0-slope*s
    local_labels = labels[ids]
    local_old = old_labels[ids] if old_labels is not None else None
    visible = np.isfinite(height) & (height >= -.3) & (height <= 1.3)
    visible_ids = np.flatnonzero(visible)
    sample = visible_ids[_plot_indices(local_labels[visible], plot_limit, np)]
    counts = _label_counts(local_labels, np)
    visible_counts = _label_counts(local_labels[visible], np)
    stats = {
        'index': record.get('index'), 'pose_index': record.get('pose_index'),
        'chain_id': record.get('chain_id'), 's_m': record.get('s'),
        'center_xyz': center.tolist(), 'forward_xy': forward.tolist(),
        'lateral_xy': lateral.tolist(), 'valid': valid,
        'interpolated': bool(record.get('interpolated', False)),
        'trajectory_guided': bool(record.get('trajectory_guided', False)),
        'completion_source': record.get('completion_source'),
        'boundary_sources': record.get('boundary_sources'),
        'previously_excluded': bool(record.get('previously_excluded', False)),
        'branch': bool(record.get('branch', False)), 'reason': record.get('reason'),
        'raw_left_valid': bool(record.get('left_valid', False)),
        'raw_right_valid': bool(record.get('right_valid', False)),
        'road_left_m': left if valid_bounds else None,
        'road_right_m': right if valid_bounds else None,
        'width_m': left-right if valid_bounds else None,
        'slice': {'longitudinal_range_m': [-half, half], 'lateral_range_m': [lo, hi],
                  'visible_height_range_m': [-.3, 1.3],
                  'height_formula': 'original_map_z - plane_z_at_center - longitudinal_slope * s',
                  'z_origin_m': z0, 'longitudinal_slope': slope,
                  'height_origin_source': 'fitted local plane' if has_plane else 'sensor height prior (no fitted plane)'},
        'all_slice_points': dict(counts, corner=int((ids < corner_count).sum()),
                                 surface=int((ids >= corner_count).sum())),
        'visible_points': visible_counts,
        'outside_vertical_plot_range': int(len(ids)-int(visible.sum())),
        'plotted_points': _label_counts(local_labels[sample], np),
        'downsampling': 'Deterministic red/blue stratified subsampling; counts use all original slice points.',
        'all_slice_height_quantiles': _quantiles(height, np),
        'road_height_quantiles': _quantiles(height[local_labels == 2], np),
        'old_new_all_slice': _comparison(local_labels, local_old, np),
        'old_new_visible': _comparison(local_labels[visible], local_old[visible] if local_old is not None else None, np),
    }
    drawing = {'u': u[sample], 'height': height[sample], 'labels': local_labels[sample],
               'lo': lo, 'hi': hi, 'z0': z0, 'valid_bounds': valid_bounds,
               'left': left, 'right': right}
    return stats, drawing


def _draw_panel(ax, record, selection, stats, drawing, np):
    red, blue = drawing['labels'] != 2, drawing['labels'] == 2
    ax.scatter(drawing['u'][red], drawing['height'][red], s=1.8, c='#ff0000',
               alpha=.42, linewidths=0, rasterized=True)
    ax.scatter(drawing['u'][blue], drawing['height'][blue], s=2.2, c='#0000ff',
               alpha=.75, linewidths=0, rasterized=True)
    if drawing['valid_bounds']:
        knots = np.asarray(record.get('profile_u', []), dtype=float)
        profile = np.asarray(record.get('profile_z', []), dtype=float)
        if knots.shape == profile.shape:
            inside = (knots >= drawing['right']) & (knots <= drawing['left'])
            profile = profile.copy()
            profile[~inside] = np.nan
            ax.plot(knots, profile-drawing['z0'], c='#202020', linewidth=1.2)
        for bound in (drawing['left'], drawing['right']):
            ax.axvline(bound, c='#d58a00', linestyle='--', linewidth=1.3)
    counts = stats['all_slice_points']
    if stats.get('trajectory_guided') and stats['valid']:
        state = 'TRAJECTORY'
    else:
        state = 'INTERPOLATED' if stats['interpolated'] else ('CONFIRMED' if stats['valid'] else 'UNKNOWN')
    width = ' | width %.2f m' % stats['width_m'] if stats['width_m'] is not None else ''
    ax.set_title('Pose %s / station %s | %s%s\n%s\nblue %s; red %s (unknown %s)' % (
        stats['pose_index'], stats['index'], state, width, selection,
        format(counts['road_blue'], ','), format(counts['total']-counts['road_blue'], ','),
        format(counts['unknown_red'], ',')), fontsize=9)
    ax.set_xlim(drawing['lo'], drawing['hi'])
    ax.set_ylim(-.3, 1.3)
    ax.set_xlabel('Lateral offset u [m]; positive = left', fontsize=9)
    ax.set_ylabel('Height above station plane origin [m]', fontsize=9)
    ax.axhline(0., c='#666666', linewidth=.5, alpha=.4)
    ax.grid(True, alpha=.15)
    ax.tick_params(labelsize=8)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'outputs_geometry',
                        help='Completed geometry output directory; audit artifacts are written here.')
    parser.add_argument('--maps', type=Path, default=ROOT/'pcd2')
    parser.add_argument('--baseline-labels', type=Path, default=ROOT/'outputs/labels.npz',
                        help='Optional old labels, indexed by original GlobalMap rows.')
    parser.add_argument('--max-points-per-panel', type=int, default=20000)
    parser.add_argument('--target-poses', type=parse_target_poses,
                        default=(120, 249, 360, 501, 600),
                        help='Comma-separated pose indices; default: 120,249,360,501,600. '
                             'More than six requested poses add plot rows.')
    args = parser.parse_args(argv)
    if not 1 <= args.max_points_per_panel <= 20000:
        parser.error('--max-points-per-panel must be between 1 and 20000')
    output = _inside_workspace(args.output)
    paths = [output/'sections.json', output/'labels.npz',
             args.maps/'GlobalMap.pcd', args.maps/'CornerMap.pcd']
    for path in paths:
        if not path.is_file():
            raise ValueError('Completed input is missing: '+str(path))
    resource_config = {'cpu_threads': 2, 'duty_cycle': .5}
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    with ResourceGuard(resource_config) as guard:
        guard.wait_if_busy()
        began = time.monotonic()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.lines import Line2D
        from pcd_io import read_pcd
        from geometry_pipeline import MapTiles, jsonable
        payload = json.loads(paths[0].read_text())
        records = payload['records']
        config = payload.get('config', {}).get('curb', {})
        selected = select_sections(records, args.target_poses)
        with np.load(paths[1], allow_pickle=False) as archive:
            labels = archive['label']
        original = read_pcd(paths[2])
        if (original.dtype.names != ('x', 'y', 'z', 'intensity') or original.dtype.itemsize != 16
                or any(original.dtype[name] != np.dtype('<f4') for name in original.dtype.names)):
            raise ValueError('Expected original float32 XYZI GlobalMap layout')
        points = original.view(np.float32).reshape(-1, 4)
        if labels.shape != (len(points),) or labels.dtype != np.uint8 or np.any(labels > 2):
            raise ValueError('Geometry labels must be uint8 0/1/2 and match every original GlobalMap row')
        corner_count = len(read_pcd(paths[3]))
        old_labels = None
        if args.baseline_labels.is_file():
            paths.append(args.baseline_labels)
            with np.load(args.baseline_labels, allow_pickle=False) as archive:
                old_labels = archive['label']
            if old_labels.shape != labels.shape:
                raise ValueError('Old labels do not match original GlobalMap row count')
        before = _source_stamp(paths)
        guard.checkpoint(time.monotonic()-began)
        spatial = MapTiles(points, corner_count, guard)
        rows = max(2, int(math.ceil(len(selected)/3.)))
        fig, axes = plt.subplots(rows, 3, figsize=(18, 5*rows))
        trajectory_mode = any(record.get('trajectory_guided', False) for record, _ in selected)
        all_stats = []
        try:
            for ax, (record, selection) in zip(axes.ravel(), selected):
                guard.check_stop(); began = time.monotonic()
                stats, drawing = extract_section(points, spatial, labels, old_labels, corner_count,
                                                 record, config, args.max_points_per_panel, np)
                stats['selection_reason'] = selection
                _draw_panel(ax, record, selection, stats, drawing, np)
                all_stats.append(stats)
                guard.checkpoint(time.monotonic()-began)
                print('DETAIL pose=%s points=%d blue=%d plotted=%d' % (
                    stats['pose_index'], stats['all_slice_points']['total'],
                    stats['all_slice_points']['road_blue'], stats['plotted_points']['total']), flush=True)
            for ax in axes.ravel()[len(selected):]:
                ax.set_visible(False)
            surface_label = 'Road / flat surface: blue' if trajectory_mode else 'Road: blue'
            profile_label = 'Accepted local surface profile' if trajectory_mode else 'Confirmed road profile'
            boundary_label = 'Surface boundaries' if trajectory_mode else 'Final accepted curbs'
            handles = [Line2D([], [], marker='.', color='#0000ff', linestyle='None', label=surface_label),
                       Line2D([], [], marker='.', color='#ff0000', linestyle='None', label='Other + unknown: red'),
                       Line2D([], [], color='#202020', label=profile_label),
                       Line2D([], [], color='#d58a00', linestyle='--', label=boundary_label)]
            fig.legend(handles=handles, loc='lower center', ncol=4, fontsize=10)
            fig.suptitle('Original GlobalMap point cross-sections with final labels\n'
                         'Longitudinal slice +/-0.5 m; local longitudinal slope removed; '
                         'red includes unconfirmed road', fontsize=13)
            fig.tight_layout(rect=(0., .055, 1., .94))
            guard.check_stop(); began = time.monotonic()
            image_path = _inside_workspace(output/'point_cross_sections.png')
            partial = _inside_workspace(output/'point_cross_sections.png.partial')
            if partial.is_symlink():
                raise ValueError('Refusing a symlink temporary plot')
            fig.savefig(str(partial), dpi=150, format='png')
            if _source_stamp(paths) != before:
                partial.unlink()
                raise RuntimeError('Inputs changed while rendering; run this audit after the main pipeline finishes')
            partial.replace(image_path)
            guard.checkpoint(time.monotonic()-began)
        finally:
            plt.close(fig)
        result = {'generated_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  'purpose': 'Original-point visual audit; no new classification or geometry inference.',
                  'coordinate_frame': 'original local map metres', 'input_stamps': before,
                  'sections_signature': payload.get('signature'), 'original_points': len(points),
                  'corner_points': corner_count, 'surface_points': len(points)-corner_count,
                  'label_rule': 'GlobalMap row index; label 2 blue, labels 0/1 red; no removed points.',
                  'display_point_limit_per_panel': args.max_points_per_panel,
                  'target_poses': list(args.target_poses),
                  'trajectory_guided_display': trajectory_mode,
                  'resources': {'cpu_threads': 2, 'duty_cycle': .5, 'nice': 19, 'gpu_used': False},
                  'plot': image_path.name, 'sections': all_stats}
        stats_path = _inside_workspace(output/'detailed_section_stats.json')
        partial = _inside_workspace(output/'detailed_section_stats.json.partial')
        if partial.is_symlink():
            raise ValueError('Refusing a symlink temporary JSON')
        partial.write_text(json.dumps(jsonable(result), indent=2, ensure_ascii=False, allow_nan=False)+'\n')
        partial.replace(stats_path)
        print('SAVED '+str(image_path)+' and '+str(stats_path), flush=True)


if __name__ == '__main__':
    try:
        main()
    except (GuardStopped, GuardResourceExceeded) as exc:
        raise SystemExit('Stopped safely: '+str(exc))

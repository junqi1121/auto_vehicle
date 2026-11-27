#!/usr/bin/env python3
"""Apply a reviewed, measured curved curb after trajectory surface union.

Only blue points in the explicitly reviewed local scope can change.  This
entry never removes points, extrapolates an end of the curb, or repaints a
different road using the main-road height plane.
"""
from workspace_runtime import activate
ROOT = activate()

import argparse
import datetime
import hashlib
import json
import logging
import resource
import time
from pathlib import Path
from resource_guard import ResourceGuard


def workspace_path(value):
    path = Path(value)
    path = (ROOT / path).resolve() if not path.is_absolute() else path.resolve()
    if path != ROOT and ROOT not in path.parents:
        raise ValueError('All task files must be inside the workspace: ' + str(path))
    return path


def save_json(path, payload):
    temporary = path.with_name(path.name + '.partial')
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2,
                                    allow_nan=False) + '\n')
    temporary.replace(path)


def apply_curb(points, labels, config):
    """Return corrected local labels and reasons, without changing inputs."""
    import numpy as np
    from curved_curb_barrier import project_curved_curb
    from geometry_pipeline import inside_polygons
    vertices = np.asarray(config['vertices_xy'], dtype=float)
    scope = inside_polygons(points[:, :2], [config['scope_polygon']])
    projection = project_curved_curb(points[:, :2], vertices)
    eligible = scope & projection['in_range']
    distance = projection['signed_distance']
    margin = float(config['boundary_margin_m'])
    if not 0 <= margin <= .25:
        raise ValueError('Boundary margin must be between zero and 25 cm')
    result = labels.copy()
    reason = np.zeros(len(points), dtype=np.uint8)
    blue = labels == 2
    raised_side = eligible & (distance > margin)
    boundary = eligible & (distance >= -margin) & (distance <= margin)
    result[blue & raised_side] = 1
    reason[blue & raised_side] = 1
    result[blue & boundary] = 0
    reason[blue & boundary] = 2
    uncertain_segments = np.asarray(config.get('uncertain_segments', []), dtype=int)
    if np.any((uncertain_segments < 0) | (uncertain_segments >= len(vertices)-1)):
        raise ValueError('Uncertain segment index is outside the curve')
    unsupported = np.isin(projection['segment_index'], uncertain_segments)
    unknown_connection = blue & raised_side & unsupported
    result[unknown_connection] = 0
    reason[unknown_connection] = 3
    return result, reason, scope, projection


def render_local(output, p, before, after, changed, config, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from geometry_pipeline import inside_polygons
    began = time.monotonic()
    vertices = np.asarray(config['vertices_xy'])
    bounds = config.get('view_bounds', [-162, -144, -128, -108])
    visible = ((p[:, 0] >= bounds[0]) & (p[:, 0] <= bounds[1]) &
               (p[:, 1] >= bounds[2]) & (p[:, 1] <= bounds[3]) &
               (p[:, 2] > .8) & (p[:, 2] < 2.35))
    fig, axes = plt.subplots(1, 3, figsize=(17, 7))
    for ax, labels, title in zip(axes[:2], [before, after],
                                 ['Before: trajectory completion', 'After: curved curb veto']):
        red = np.flatnonzero(visible & (labels != 2))
        blue = np.flatnonzero(visible & (labels == 2))
        ax.scatter(p[red, 0], p[red, 1], c='red', s=.7, alpha=.32, rasterized=True)
        ax.scatter(p[blue, 0], p[blue, 1], c='blue', s=2, alpha=.8, rasterized=True)
        ax.set_title(title)
    ax = axes[2]
    low = np.flatnonzero(visible)
    ax.scatter(p[low, 0], p[low, 1], c='0.7', s=.5, alpha=.3, rasterized=True)
    removed = np.flatnonzero(changed & visible)
    retained = np.flatnonzero((after == 2) & visible)
    ax.scatter(p[retained, 0], p[retained, 1], c='blue', s=1, alpha=.5, label='Retained road')
    ax.scatter(p[removed, 0], p[removed, 1], c='darkorange', s=5, label='Blue corrected to red')
    ax.set_title('Changed points only (orange)')
    polygon = np.asarray(config['scope_polygon'])
    for ax in axes:
        for k in range(len(vertices)-1):
            uncertain = k in config.get('uncertain_segments', [])
            ax.plot(vertices[k:k+2, 0], vertices[k:k+2, 1],
                    color='darkorange' if uncertain else 'limegreen',
                    ls='--' if uncertain else '-', lw=2,
                    label=('Measured curb' if k == 0 else
                           'Uncertain connection' if uncertain else None))
        ax.plot(np.r_[polygon[:, 0], polygon[0, 0]],
                np.r_[polygon[:, 1], polygon[0, 1]], color='0.4', ls='--', lw=.7)
        xy = np.asarray(config['reported_pose_xy'])
        yaw = np.radians(config['reported_pose_yaw_degrees'])
        ax.scatter([xy[0]], [xy[1]], c='yellow', edgecolors='black', marker='*', s=90, zorder=8)
        ax.arrow(xy[0], xy[1], 2*np.cos(yaw), 2*np.sin(yaw), width=.05,
                 color='black', length_includes_head=True, zorder=7)
        ax.set_xlim(bounds[:2]); ax.set_ylim(bounds[2:]); ax.set_aspect('equal')
        ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]'); ax.grid(alpha=.2)
    axes[2].legend(loc='upper right', fontsize=8)
    fig.tight_layout(); fig.savefig(output/'curved_curb_before_after.png', dpi=170)
    plt.close(fig)
    guard.checkpoint(time.monotonic()-began)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='curved_curb_constraint.json')
    parser.add_argument('--output', default='outputs_curved_curb')
    parser.add_argument('--preview-only', action='store_true', help='Validate local changes without full map export')
    args = parser.parse_args()
    output = workspace_path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    config_path = workspace_path(args.config)
    config_bytes = config_path.read_bytes()
    config = json.loads(config_bytes)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    started = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_pipeline import inside_polygons
        baseline = ROOT/'outputs_trajectory'
        source_paths = [ROOT/'pcd2/GlobalMap.pcd', baseline/'labels.npz',
                        baseline/'GlobalMap_XYZRGB.pcd', config_path]
        stamps = {str(p): (p.stat().st_size, p.stat().st_mtime_ns) for p in source_paths}
        original = read_pcd(source_paths[0])
        all_points = original.view(np.float32).reshape(-1, 4)
        with np.load(ROOT/'outputs_curved_curb/roi.npz') as archive:
            points = archive['points']; ids = archive['source_indices']
            cached_labels = archive['labels']
        if not np.array_equal(points.view(np.uint32), all_points[ids].view(np.uint32)):
            raise ValueError('ROI cache no longer matches original points')
        with np.load(baseline/'labels.npz') as archive:
            arrays = {name: archive[name] for name in archive.files}
        labels = arrays['label']
        before = labels[ids].copy()
        if not np.array_equal(before, cached_labels):
            raise ValueError('ROI labels are stale; inspect the current input again')
        after = before.copy(); reason = np.zeros(len(points), dtype=np.uint8)
        scope = np.zeros(len(points), dtype=bool)
        for first in range(0, len(points), 50000):
            began = time.monotonic(); last = first+50000
            after[first:last], reason[first:last], scope[first:last], _ = apply_curb(
                points[first:last], before[first:last], config)
            guard.checkpoint(time.monotonic()-began)
        changed = before != after
        assert not np.any(changed & ~scope)
        assert not np.any((after == 2) & (before != 2))
        assert np.all(before[changed] == 2)
        witnesses = []
        for region in config.get('road_witness_regions', []):
            hit = inside_polygons(points[:, :2], [region['polygon']]) & (before == 2)
            if not hit.any():
                raise ValueError('Road witness has no existing blue points: ' + region['name'])
            if np.any(after[hit] != 2):
                raise ValueError('Correction crosses a reviewed road witness: ' + region['name'])
            witnesses.append({'name': region['name'], 'original_blue_points': int(hit.sum()),
                              'all_existing_blue_preserved': True})
        render_local(output, points, before, after, changed, config, guard)
        local_report = {
            'roi_points': len(points), 'scope_points': int(scope.sum()),
            'before_blue_roi': int((before == 2).sum()), 'after_blue_roi': int((after == 2).sum()),
            'blue_changed_to_nonroad': int((reason == 1).sum()),
            'blue_changed_to_uncertain_boundary': int((reason == 2).sum()),
            'blue_changed_to_uncertain_connection': int((reason == 3).sum()),
            'added_blue': 0, 'all_changes_within_reviewed_scope': True,
            'road_witnesses': witnesses,
            'changed_xyz_bounds': [points[changed, :3].min(axis=0).tolist(),
                                   points[changed, :3].max(axis=0).tolist()] if changed.any() else None}
        save_json(output/'local_correction_review.json', local_report)
        print(json.dumps(local_report, ensure_ascii=False), flush=True)
        if args.preview_only:
            return
        if not changed.any():
            raise ValueError('No misclassified blue points were corrected; inspect the constraint')
        labels[ids] = after
        full_reason = np.zeros(len(original), dtype=np.uint8)
        full_reason[ids] = reason
        arrays['curb_correction'] = full_reason
        arrays['curb_correction_names'] = np.asarray(['unchanged', 'raised_side_of_reviewed_curb',
                                                     'uncertain_curb_boundary', 'uncertain_curb_connection'])
        # Existing confidence stores support for a BLUE road classification.
        # A confirmed curb veto is recorded separately in curb_correction.
        arrays['confidence'][ids[changed]] = 0.
        for name in ('geometry_provenance', 'scene_kind'):
            arrays[name][ids[changed]] = 0
        with np.load(baseline/'labels.npz') as archive:
            source_labels = archive['label']
        verified_changes = 0
        for first in range(0, len(original), 100000):
            began = time.monotonic(); last = first+100000
            difference = labels[first:last] != source_labels[first:last]
            assert np.array_equal(difference, full_reason[first:last] > 0)
            verified_changes += int(difference.sum())
            guard.checkpoint(time.monotonic()-began)
        assert verified_changes == int(changed.sum())
        from geometry_products import _write_and_verify, write_map_previews
        print('EXPORT original rows=%d changed=%d' % (len(original), verified_changes), flush=True)
        verification, counts, means, extent = _write_and_verify(
            output/'GlobalMap_XYZRGB.pcd', original, labels, arrays['confidence'], guard)
        verification['all_labels_outside_changed_indices_identical_to_baseline'] = True
        verification['labels_checked'] = len(original)
        verification['changed_labels'] = verified_changes
        save_json(output/'verification.json', verification)
        began = time.monotonic()
        with (output/'labels.npz.partial').open('wb') as stream:
            np.savez(stream, **arrays)
        (output/'labels.npz.partial').replace(output/'labels.npz')
        with (output/'changed_points.npz.partial').open('wb') as stream:
            np.savez(stream, source_index=ids[changed], previous_label=before[changed],
                     corrected_label=after[changed], reason=reason[changed])
        (output/'changed_points.npz.partial').replace(output/'changed_points.npz')
        guard.checkpoint(time.monotonic()-began)
        previews = write_map_previews(original, labels, [], output, guard, baseline/'labels.npz')
        if stamps != {str(p): (p.stat().st_size, p.stat().st_mtime_ns) for p in source_paths}:
            raise ValueError('An input changed during correction')
        usage = resource.getrusage(resource.RUSAGE_SELF)
        report = {
            'status': 'completed_local_curved_curb_correction',
            'completed_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'input_map': str(source_paths[0]), 'baseline_labels': str(baseline/'labels.npz'),
            'constraint_sha256': hashlib.sha256(config_bytes).hexdigest(),
            'configuration': config, 'local_review': local_report,
            'verification': verification, 'map_previews': previews,
            'inputs_and_previous_outputs_unchanged': True,
            'confidence_semantics': 'Existing field is road support: all corrected non-blue points have zero confidence; curb_correction records the veto reason.',
            'elapsed_seconds': time.monotonic()-started,
            'cpu_seconds': usage.ru_utime+usage.ru_stime,
            'peak_rss_gib': usage.ru_maxrss/(1024**2),
            'resources': {'cpu_threads': 2, 'nice': 19, 'duty_cycle': .5, 'gpu': False},
            'limitations': ['Local image-assisted measured curb constraint, not a full-map automatic curb retraining.',
                            'Curb transition band is red/unknown; original XYZ and point order are preserved.',
                            'No change to road labels outside this reviewed local correction.']}
        save_json(output/'report.json', report)
        print('COMPLETE blue=%d red=%d corrected=%d' %
              (int(counts[2]), int(counts[0]+counts[1]), verified_changes), flush=True)


if __name__ == '__main__':
    main()

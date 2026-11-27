#!/usr/bin/env python3
"""Correct reviewed low-curb lawn leakage after merged trajectory completion."""
from workspace_runtime import activate
ROOT = activate()
import argparse
import datetime
import hashlib
import json
import logging
import resource
import time
from resource_guard import ResourceGuard
from refine_surface_continuity import save_json


def render_comparison(out, points, before, after, reason, config, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    began = time.monotonic()
    bounds = config.get('view_bounds', [-42, 20, -6, 21])
    zrange = config.get('view_z_range', [-2.9, -1.1])
    visible = ((points[:, 2] >= zrange[0]) & (points[:, 2] <= zrange[1]))
    fig, axes = plt.subplots(1, 3, figsize=(18, 7))
    for ax, lab, title in zip(axes[:2], [before, after],
                             ['Before: rectangular grass leakage', 'After: low curb and planted-bed boundaries']):
        for mask, color, alpha in [(visible & (lab != 2), 'red', .40),
                                   (visible & (lab == 2), 'blue', .65)]:
            ax.scatter(points[mask, 0], points[mask, 1], s=.5, c=color, alpha=alpha, rasterized=True)
        ax.set_title(title, fontsize=10)
    ax = axes[2]
    ax.scatter(points[visible, 0], points[visible, 1], s=.35, c='silver', alpha=.4, rasterized=True)
    for value, color, label in [(1, 'darkorange', 'Planted ground -> nonroad'),
                                 (2, 'purple', 'Boundary band -> unknown')]:
        mask = reason == value
        ax.scatter(points[mask, 0], points[mask, 1], s=1.1, c=color, label=label, rasterized=True)
    ax.set_title('Changed labels only', fontsize=10); ax.legend(fontsize=7)
    for ax in axes:
        for region in config['lawn_regions']:
            for chain in region.get('physical_curb_polylines_xy', []):
                chain = np.asarray(chain)
                ax.plot(chain[:, 0], chain[:, 1], color='limegreen', lw=1.)
        xy = config['reported_pose_xy']; angle = np.radians(config['reported_pose_yaw_degrees'])
        ax.scatter(*xy, c='yellow', marker='*', s=70, edgecolors='black', zorder=5)
        ax.arrow(*xy, 2.5*np.cos(angle), 2.5*np.sin(angle), width=.06, color='black', zorder=4)
        ax.set_xlim(bounds[:2]); ax.set_ylim(bounds[2:]); ax.set_aspect('equal')
        ax.grid(alpha=.15); ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]')
    fig.tight_layout()
    fig.savefig(out/'lawn_boundary_before_after.png', dpi=170, bbox_inches='tight')
    plt.close(fig)
    guard.checkpoint(time.monotonic()-began)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--preview-only', action='store_true')
    group.add_argument('--export-reviewed', action='store_true')
    args = parser.parse_args()
    out = ROOT/'outputs_lawn_boundary'; out.mkdir(exist_ok=True)
    baseline = ROOT/'outputs_east_access'
    config_path = ROOT/'lawn_boundary_constraint.json'
    config = json.loads(config_path.read_text())
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    started = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from lawn_boundary import apply_lawn_boundary
        paths = [ROOT/'pcd2/GlobalMap.pcd', baseline/'GlobalMap_XYZRGB.pcd', baseline/'labels.npz',
                 out/'roi_complete.npz', config_path, ROOT/'lawn_boundary.py',
                 ROOT/'refine_lawn_boundary.py', ROOT/'curved_curb_barrier.py', ROOT/'geometry_pipeline.py']

        def stamps():
            return {str(p.relative_to(ROOT)): [p.stat().st_size, p.stat().st_mtime_ns] for p in paths}

        def hashes():
            result = {}
            for name in ['local_labels.npz', 'local_review.json']:
                began = time.monotonic(); digest = hashlib.sha256()
                with (out/name).open('rb') as stream:
                    for block in iter(lambda: stream.read(1024*1024), b''):
                        digest.update(block)
                result[name] = digest.hexdigest()
                guard.checkpoint(time.monotonic()-began)
            return result

        initial = stamps()
        original = read_pcd(paths[0]); full = original.view(np.float32).reshape(-1, 4)
        with np.load(out/'roi_complete.npz') as cache:
            points = cache['points']; ids = cache['source_indices']; before = cache['labels']
        began = time.monotonic()
        assert np.array_equal(full[ids].view(np.uint32), points.view(np.uint32))
        assert len(np.unique(ids)) == len(ids)
        guard.checkpoint(time.monotonic()-began)
        if args.export_reviewed:
            assert initial == json.loads((out/'preview_input_stamps.json').read_text()), 'Preview inputs changed'
            assert hashes() == json.loads((out/'preview_artifact_sha256.json').read_text()), 'Reviewed labels changed'
            with np.load(out/'local_labels.npz') as cache:
                assert np.array_equal(ids, cache['source_index']) and np.array_equal(before, cache['before'])
                after = cache['after']; reason = cache['reason']; region = cache['region']; scope = cache['scope']
            review = json.loads((out/'local_review.json').read_text())
        else:
            after = before.copy(); reason = np.zeros(len(points), np.uint8)
            region = reason.copy(); scope = np.zeros(len(points), bool)
            for first in range(0, len(points), 25000):
                began = time.monotonic(); last = first+25000
                after[first:last], reason[first:last], region[first:last], scope[first:last] = apply_lawn_boundary(
                    points[first:last], before[first:last], config)
                guard.checkpoint(time.monotonic()-began)
            changed = after != before
            review = {'before_blue_roi': int((before == 2).sum()), 'after_blue_roi': int((after == 2).sum()),
                      'added_blue': 0, 'removed_blue': int(changed.sum()),
                      'planted_ground_nonroad': int((reason == 1).sum()),
                      'uncertain_boundary': int((reason == 2).sum()),
                      'per_region': {item['name']: int(((region == i+1) & changed).sum())
                                     for i, item in enumerate(config['lawn_regions'])},
                      'changed_xyz_bounds': [points[changed, :3].min(axis=0).tolist(),
                                             points[changed, :3].max(axis=0).tolist()] if changed.any() else [],
                      'rule': 'Final boundary constraint after all section unions and previous-blue retention.',
                      'z_rule': 'No grass-road height ordering assumed; local reviewed planted-bed boundaries.',
                      'outside_scope_labels_unchanged': True, 'existing_nonblue_labels_unchanged': True}
            with (out/'local_labels.npz.partial').open('wb') as stream:
                np.savez(stream, source_index=ids, before=before, after=after, reason=reason, region=region, scope=scope)
            (out/'local_labels.npz.partial').replace(out/'local_labels.npz')
            save_json(out/'local_review.json', review)
            render_comparison(out, points, before, after, reason, config, guard)
            assert initial == stamps()
            save_json(out/'preview_input_stamps.json', initial)
            save_json(out/'preview_artifact_sha256.json', hashes())
        changed = after != before
        assert np.array_equal(changed, reason > 0)
        assert np.all(before[changed] == 2) and np.all(after[changed] != 2)
        assert not np.any(changed & ~scope)
        print(json.dumps(review), flush=True)
        if args.preview_only:
            return

        with np.load(baseline/'labels.npz') as cache:
            arrays = {key: cache[key] for key in cache.files}
        assert np.array_equal(arrays['label'][ids], before)
        old = arrays['label'].copy()
        arrays['label'][ids] = after
        full_reason = np.zeros(len(full), np.uint8); full_reason[ids] = reason
        arrays['lawn_boundary_correction'] = full_reason
        arrays['lawn_boundary_names'] = np.asarray(['unchanged', 'reviewed_planted_ground_red', 'uncertain_low_curb_band_red'])
        changed_ids = ids[changed]
        arrays['confidence'][changed_ids] = 0.
        arrays['geometry_provenance'][changed_ids] = 0; arrays['scene_kind'][changed_ids] = 0
        preserved = {}
        for name in ['curb_correction', 'surface_continuity', 'entry_boundary_correction', 'east_access_correction']:
            mask = arrays[name] > 0
            assert np.array_equal(arrays['label'][mask], old[mask]), name
            preserved[name] = int(mask.sum())
        for first in range(0, len(full), 100000):
            began = time.monotonic(); last = first+100000
            assert np.array_equal(arrays['label'][first:last] != old[first:last], full_reason[first:last] > 0)
            guard.checkpoint(time.monotonic()-began)
        from geometry_products import _write_and_verify, write_map_previews
        print('EXPORT changes=%d previous corrections=%s' % (len(changed_ids), preserved), flush=True)
        verification, counts, _, _ = _write_and_verify(out/'GlobalMap_XYZRGB.pcd', original, arrays['label'], arrays['confidence'], guard)
        verification.update(labels_checked=len(full), labels_outside_changed_indices_equal=True,
                            previous_corrections_preserved=preserved, added_blue=0, removed_blue=len(changed_ids))
        save_json(out/'verification.json', verification)
        with (out/'labels.npz.partial').open('wb') as stream:
            np.savez(stream, **arrays)
        (out/'labels.npz.partial').replace(out/'labels.npz')
        with (out/'changed_points.npz').open('wb') as stream:
            np.savez(stream, source_index=changed_ids, before=before[changed], after=after[changed],
                     reason=reason[changed], region=region[changed])
        previews = write_map_previews(original, arrays['label'], [], out, guard, baseline/'labels.npz')
        previews['frame_id'] = 'map'
        assert initial == stamps()
        usage = resource.getrusage(resource.RUSAGE_SELF)
        report = {'status': 'completed_low_curb_lawn_boundary_correction', 'config': config,
                  'quality_review': review, 'verification': verification, 'map_previews': previews,
                  'inputs_and_previous_outputs_unchanged': True, 'elapsed_seconds': time.monotonic()-started,
                  'peak_rss_gib': usage.ru_maxrss/(1024**2), 'cpu_seconds': usage.ru_utime+usage.ru_stime,
                  'timing_note': 'Resources describe this invocation, not the separate preview and evidence jobs.',
                  'completed_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  'limits': ['Local reviewed planted beds; no whole-map automatic semantic accuracy claim.',
                             'Low or ambiguous curb bands are unknown red, not confirmed grass.',
                             'No new points, image inference, bag replay or live ROS actions.']}
        save_json(out/'report.json', report)
        print('COMPLETE blue=%d red=%d corrected=%d' % (counts[2], counts[0]+counts[1], len(changed_ids)), flush=True)


if __name__ == '__main__':
    main()

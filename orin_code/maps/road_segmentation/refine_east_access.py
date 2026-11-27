#!/usr/bin/env python3
"""Repair the reviewed east junction using measured curbs and local road height.

The original map and all earlier corrections remain immutable. Preview first,
then export the identical reviewed labels with --export-reviewed.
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
from resource_guard import ResourceGuard
from refine_surface_continuity import save_json, classify_local, coverage_review, render_local


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--preview-only', action='store_true')
    mode.add_argument('--export-reviewed', action='store_true')
    args = parser.parse_args()
    out = ROOT/'outputs_east_access'
    out.mkdir(exist_ok=True)
    baseline = ROOT/'outputs_entry_boundary'
    config_path = ROOT/'east_access_constraint.json'
    config = json.loads(config_path.read_text())
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    start = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        input_paths = [ROOT/'pcd2/GlobalMap.pcd', baseline/'labels.npz',
                       baseline/'GlobalMap_XYZRGB.pcd', out/'roi.npz', config_path,
                       ROOT/'map_surface_grid.py', ROOT/'refine_surface_continuity.py',
                       ROOT/'continuous_surface_mesh.py', ROOT/'refine_east_access.py',
                       ROOT/'geometry_pipeline.py', ROOT/'curved_curb_barrier.py',
                       out/'reviewed_access_curbs.json']

        def stamps():
            return {str(path.relative_to(ROOT)): [path.stat().st_size, path.stat().st_mtime_ns]
                    for path in input_paths}

        initial_stamps = stamps()

        def artifact_hashes():
            hashes = {}
            for name in ['local_surface_labels.npz', 'surface_fit_report.json', 'local_surface_review.json']:
                began = time.monotonic()
                digest = hashlib.sha256()
                with (out/name).open('rb') as stream:
                    for block in iter(lambda: stream.read(1024*1024), b''):
                        digest.update(block)
                hashes[name] = digest.hexdigest()
                guard.checkpoint(time.monotonic()-began)
            return hashes
        original = read_pcd(input_paths[0])
        full = original.view(np.float32).reshape(-1, 4)
        with np.load(out/'roi.npz') as cache:
            points = cache['points']; ids = cache['source_indices']
            before = cache['labels']; corner = cache['is_corner']
        began = time.monotonic()
        assert np.array_equal(full[ids].view(np.uint32), points.view(np.uint32))
        assert len(np.unique(ids)) == len(ids)
        guard.checkpoint(time.monotonic()-began)

        if args.export_reviewed:
            assert json.loads((out/'preview_input_stamps.json').read_text()) == initial_stamps, 'Preview inputs changed; regenerate preview'
            assert json.loads((out/'preview_artifact_sha256.json').read_text()) == artifact_hashes(), 'Reviewed label artifacts changed'
            with np.load(out/'local_surface_labels.npz') as cache:
                assert np.array_equal(ids, cache['source_index'])
                assert np.array_equal(before, cache['before'])
                after = cache['after']; reason = cache['reason']; scope = cache['scope']
            fit_report = json.loads((out/'surface_fit_report.json').read_text())
            review = json.loads((out/'local_surface_review.json').read_text())
        else:
            from map_surface_grid import build_measured_grid
            from continuous_surface_mesh import TriangleSurfaceIndex
            print('FIT measured east access surface', flush=True)
            triangles, nodes, fit_report = build_measured_grid(points, corner, config, guard)
            print(json.dumps(fit_report), flush=True)
            surface = TriangleSurfaceIndex(triangles, bin_size=1.)
            after, reason, z, distance, scope, inside = classify_local(points, before, surface, config, guard)
            review = coverage_review(points, before, after, z, inside & scope, distance, config)
            review.update(added_blue=int((reason == 1).sum()), removed_blue=int((reason > 1).sum()),
                          reason_counts={str(k): int((reason == k).sum()) for k in range(7)},
                          outside_scope_labels_unchanged=True)
            save_json(out/'local_surface_review.json', review)
            save_json(out/'surface_fit_report.json', fit_report)
            with (out/'surface_model.npz').open('wb') as stream:
                np.savez(stream, triangles=triangles, **nodes)
            with (out/'local_surface_labels.npz').open('wb') as stream:
                np.savez(stream, source_index=ids, before=before, after=after, reason=reason,
                         predicted_z=z, boundary_distance=distance, inside=inside, scope=scope)
            render_local(out, points, before, after, reason, z, config, guard)
            assert initial_stamps == stamps()
            save_json(out/'preview_input_stamps.json', initial_stamps)
            save_json(out/'preview_artifact_sha256.json', artifact_hashes())
        changed = after != before
        assert np.array_equal(changed, reason > 0)
        assert not np.any(changed & ~scope)
        print(json.dumps(review), flush=True)
        if args.preview_only:
            return

        with np.load(baseline/'labels.npz') as archive:
            arrays = {name: archive[name] for name in archive.files}
        assert np.array_equal(arrays['label'][ids], before)
        old = arrays['label'].copy()
        arrays['label'][ids] = after
        why = np.zeros(len(full), np.uint8)
        why[ids] = reason
        arrays['east_access_correction'] = why
        arrays['east_access_correction_names'] = np.asarray([
            'unchanged', 'measured_east_access_floor_blue', 'outside_measured_road',
            'uncertain_curb_margin', 'above_measured_floor', 'below_measured_floor_unknown',
            'reviewed_raised_platform_missing_curb_unknown'])
        add_ids = ids[reason == 1]; remove_ids = ids[reason > 1]
        arrays['confidence'][add_ids] = .8
        arrays['confidence'][remove_ids] = 0.
        arrays['geometry_provenance'][add_ids] = len(arrays['provenance_names'])
        arrays['provenance_names'] = np.append(arrays['provenance_names'], 'east_access_measured_surface')
        arrays['scene_kind'][add_ids] = len(arrays['scene_names'])
        arrays['scene_names'] = np.append(arrays['scene_names'], 'east_access_road_and_branch')
        for name in ['geometry_provenance', 'scene_kind']:
            arrays[name][remove_ids] = 0
        preserved = {}
        for name in ['curb_correction', 'surface_continuity', 'entry_boundary_correction']:
            mask = arrays[name] > 0
            assert np.array_equal(arrays['label'][mask], old[mask]), name
            preserved[name] = int(mask.sum())
        total = 0
        for first in range(0, len(full), 100000):
            began = time.monotonic(); last = first+100000
            difference = arrays['label'][first:last] != old[first:last]
            assert np.array_equal(difference, why[first:last] > 0)
            total += int(difference.sum())
            guard.checkpoint(time.monotonic()-began)

        from geometry_products import _write_and_verify, write_map_previews
        print('EXPORT changed=%d previous corrections=%s' % (total, preserved), flush=True)
        verification, counts, means, extent = _write_and_verify(
            out/'GlobalMap_XYZRGB.pcd', original, arrays['label'], arrays['confidence'], guard)
        verification.update(labels_checked=len(full), labels_outside_changed_indices_equal=True,
                            previous_corrections_preserved=preserved,
                            added_blue=len(add_ids), removed_blue=len(remove_ids),
                            final_blue=int(counts[2]), final_red=int(counts[0]+counts[1]))
        save_json(out/'verification.json', verification)
        with (out/'labels.npz.partial').open('wb') as stream:
            np.savez(stream, **arrays)
        (out/'labels.npz.partial').replace(out/'labels.npz')
        with (out/'changed_points.npz').open('wb') as stream:
            np.savez(stream, source_index=ids[changed], before=before[changed],
                     after=after[changed], reason=reason[changed])
        preview = write_map_previews(original, arrays['label'], [], out, guard, baseline/'labels.npz')
        assert initial_stamps == stamps()
        usage = resource.getrusage(resource.RUSAGE_SELF)
        report = {'status': 'completed_east_access_curb_and_surface_repair', 'config': config,
                  'surface_model': fit_report, 'quality_review': review, 'verification': verification,
                  'map_previews': preview, 'inputs_and_previous_outputs_unchanged': True,
                  'elapsed_seconds': time.monotonic()-start, 'peak_rss_gib': usage.ru_maxrss/(1024**2),
                  'cpu_seconds': usage.ru_utime+usage.ru_stime,
                  'completed_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  'limits': ['Local reviewed geometry, not full-map semantic ground truth.',
                             'Uncertain or unmeasured cells do not gain blue labels.',
                             'Every output point is an unchanged original GlobalMap row.']}
        save_json(out/'report.json', report)
        print('COMPLETE blue=%d red=%d added=%d removed=%d' % (
            counts[2], counts[0]+counts[1], len(add_ids), len(remove_ids)), flush=True)


if __name__ == '__main__':
    main()

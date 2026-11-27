#!/usr/bin/env python3
"""Refine the full map using measured curb geometry; no ROS or neural inference."""
from workspace_runtime import activate
ROOT = activate()

import argparse
from dataclasses import asdict
import hashlib
import json
import logging
from pathlib import Path
import resource
import time
import yaml
from resource_guard import ResourceGuard, GuardStopped, GuardResourceExceeded


def atomic_json(path, value):
    from geometry_pipeline import jsonable
    temporary = path.with_name(path.name + '.partial')
    temporary.write_text(json.dumps(jsonable(value), ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def signature(paths, config):
    sources = []
    for path in paths:
        stat = path.stat()
        sources.append([str(path.resolve()), stat.st_size, stat.st_mtime_ns])
    return hashlib.sha256(json.dumps({'sources': sources, 'config': config}, sort_keys=True).encode()).hexdigest()


def verify_feature_partition(points, corner, surface, guard):
    import numpy as np
    if len(points) != len(corner)+len(surface):
        raise ValueError('GlobalMap must contain the exact CornerMap followed by SurfMap')
    for offset, feature in ((0, corner), (len(corner), surface)):
        for first in range(0, len(feature), 100000):
            began = time.monotonic(); last = min(len(feature), first+100000)
            for name in ('x', 'y', 'z', 'intensity'):
                if not np.array_equal(points[name][offset+first:offset+last].view('<u4'), feature[name][first:last].view('<u4')):
                    raise ValueError('GlobalMap/feature partition is not exact: '+name)
            guard.checkpoint(time.monotonic()-began)


def semantic_audit(labels, old_labels, evidence_path, guard):
    import numpy as np
    began = time.monotonic()
    old_road = old_labels == 2
    new_road = labels == 2
    result = {'prior_use': 'audit only; no visual seed requirement or semantic veto',
              'old_road_points': int(old_road.sum()), 'new_road_points': int(new_road.sum()),
              'both_road_points': int((old_road & new_road).sum()),
              'newly_blue_points': int((~old_road & new_road).sum()),
              'previous_blue_now_red': int((old_road & ~new_road).sum())}
    guard.checkpoint(time.monotonic()-began)
    if evidence_path.exists():
        with np.load(evidence_path, allow_pickle=False) as evidence:
            obs = evidence['observations']
            for key in ('road', 'sidewalk', 'terrain'):
                began = time.monotonic(); probability = evidence[key]
                if len(probability) != len(labels):
                    raise ValueError('old semantic evidence no longer matches input map')
                threshold = .8 if key == 'road' else .65
                high = (obs >= 2) & (probability >= threshold)
                result['new_blue_with_old_high_'+key] = int((new_road & high).sum())
                result['new_nonroad_with_old_high_'+key] = int(((labels == 1) & high).sum())
                guard.checkpoint(time.monotonic()-began)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', choices=('sample', 'all', 'export'), default='all')
    parser.add_argument('--config', type=Path, default=ROOT/'config.yaml')
    parser.add_argument('--output', type=Path, default=ROOT/'outputs_geometry')
    parser.add_argument('--force-sections', action='store_true')
    args = parser.parse_args()
    output = args.output.resolve()
    if ROOT not in output.parents:
        raise ValueError('output must be a child of the task workspace')
    output.mkdir(parents=True, exist_ok=True)
    base = yaml.safe_load(args.config.read_text())
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    started = time.monotonic()
    with ResourceGuard(base['resources']) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from curb_geometry import CurbConfig, analyze_section, refine_section_sequence
        from geometry_pipeline import MapTiles, route_stations, inside_polygons, classify_original_points
        from geometry_products import create_geometry_products, write_section_previews

        curb_config = CurbConfig(**base.get('curb_geometry', {}))
        polygons = base.get('exclusion_polygons', [])
        maps = Path(base['maps'])
        source_paths = [maps/name for name in ('GlobalMap.pcd','CornerMap.pcd','SurfMap.pcd','transformations.pcd')]
        input_before = {str(p): (p.stat().st_size, p.stat().st_mtime_ns) for p in source_paths}
        global_struct = read_pcd(source_paths[0])
        corner = read_pcd(source_paths[1]); surface = read_pcd(source_paths[2])
        if global_struct.dtype.names != ('x','y','z','intensity') or global_struct.dtype.itemsize != 16:
            raise ValueError('expected original float32 XYZI GlobalMap layout')
        verify_feature_partition(global_struct, corner, surface, guard)
        poses = read_pcd(source_paths[3])
        points = global_struct.view(np.float32).reshape(-1, 4)
        print('INPUT points=%d corner=%d surface=%d'%(len(points),len(corner),len(surface)), flush=True)
        spatial = MapTiles(points, len(corner), guard)
        effective = {'curb': asdict(curb_config), 'resources': base['resources'],
                     'exclusion_polygons': polygons, 'station_step_m': 1.,
                     'point_height_tolerance_m': .08, 'boundary_inset_m': .10,
                     'short_gap_policy': 'max 3m, compatible measured boundaries on both ends',
                     'preserve_all_original_points': True, 'rgb': {'road': [0,0,255], 'other': [255,0,0]},
                     'prior_segmentation': 'audit only'}
        code_paths = [ROOT/name for name in ('curb_geometry.py','geometry_pipeline.py','branch_geometry.py','refine_map_geometry.py')]
        fingerprint = signature(source_paths+code_paths, effective)
        stations_path = output/'sections.json'
        cached = None
        if args.stage != 'sample' and stations_path.exists() and not args.force_sections:
            candidate = json.loads(stations_path.read_text())
            if candidate.get('signature') == fingerprint:
                cached = candidate
        if cached is not None:
            records = cached['records']; branch_diagnostics = cached.get('branch_diagnostics', {})
            print('SECTIONS reuse verified input/config cache', flush=True)
        else:
            seeds = route_stations(poses)
            if args.stage == 'sample':
                target_poses = [25,120,249,360,501,600,700]
                centers = [min(seeds, key=lambda r: abs(r['pose_index']-p)) for p in target_poses]
                seeds = [r for r in seeds if any(r['chain_id']==c['chain_id'] and abs(r['s']-c['s'])<=6. for c in centers)]
            records = []
            for count, seed in enumerate(seeds):
                guard.check_stop(); began = time.monotonic()
                surf, corners = spatial.query(seed['center'], 19.)
                record = analyze_section(surf, corners, seed['center'], seed['forward'], curb_config)
                record.update(seed)
                if inside_polygons(np.asarray(seed['center'])[None,:2], polygons)[0]:
                    record['valid'] = False; record['observed'] = False
                    record['excluded'] = True; record['reason'] = 'reviewed pedestrian/plaza exclusion'
                records.append(record)
                guard.checkpoint(time.monotonic()-began)
                if count%25 == 0 or count+1 == len(seeds):
                    print('SECTION %d/%d pose=%d candidate=%s reason=%s'%(count+1,len(seeds),seed['pose_index'],record.get('valid'),record.get('reason')),flush=True)
            records = refine_section_sequence(records, curb_config)
            # Explicit reviewed regions are not overridden by sequence inference.
            for record in records:
                if record.get('excluded'):
                    record['valid'] = False; record['reason'] = 'reviewed pedestrian/plaza exclusion'
            branch_diagnostics = {'status':'not run in sample mode'}
            if args.stage != 'sample':
                from branch_geometry import detect_branches
                last_checkpoint = [time.monotonic()]
                def checkpoint():
                    now = time.monotonic()
                    guard.checkpoint(now-last_checkpoint[0]); last_checkpoint[0] = time.monotonic()
                branches, branch_diagnostics = detect_branches(
                    records, spatial.query, analyze_section, refine_section_sequence,
                    {'curb':curb_config, 'exclusion_polygons':polygons}, checkpoint)
                records.extend(branches)
            save_dir = output/'sample' if args.stage == 'sample' else output
            save_dir.mkdir(exist_ok=True)
            atomic_json(save_dir/'sections.json', {'signature':fingerprint,'records':records,
                                                  'branch_diagnostics':branch_diagnostics,'config':effective})
        valid = [r for r in records if r.get('valid')]
        print('ACCEPTED sections=%d/%d'%(len(valid),len(records)),flush=True)
        if args.stage == 'sample':
            write_section_previews(records, output/'sample', guard=guard)
            return
        if not valid:
            raise RuntimeError('No reliable paired curbs; inspect sections.json instead of exporting a claimed road result')
        labels, confidence, provenance, classification = classify_original_points(points, spatial, records, polygons, guard)
        with (output/'labels.partial').open('wb') as stream:
            np.savez(stream, label=labels, confidence=confidence, geometry_provenance=provenance,
                     label_names=np.asarray(['unknown_red','geometric_nonroad_red','road_blue']),
                     source_index_rule=np.asarray('row equals original GlobalMap index; no point removal'),
                     confidence_note=np.asarray('heuristic geometry score, not calibrated accuracy'))
        (output/'labels.partial').replace(output/'labels.npz')
        baseline_path = ROOT/'outputs/labels.npz'
        with np.load(baseline_path, allow_pickle=False) as previous:
            old_labels = previous['label']
        audit = semantic_audit(labels, old_labels, ROOT/'outputs/fusion_evidence.npz', guard)
        from geometry_quality import compare_geometry
        quality = compare_geometry(points, spatial, records, labels, old_labels, guard)
        atomic_json(output/'quality_review.json', quality)
        del spatial
        print('EXPORT road=%d red=%d'%(classification['road_points'],len(points)-classification['road_points']),flush=True)
        products = create_geometry_products(global_struct, labels, confidence, records, output, guard,
                                             baseline_labels_path=baseline_path)
        input_after = {str(p): (p.stat().st_size, p.stat().st_mtime_ns) for p in source_paths}
        if input_before != input_after:
            raise RuntimeError('input metadata changed during processing; result must be reviewed')
        widths = np.asarray([float(r['road_left'])-float(r['road_right']) for r in valid])
        usage = resource.getrusage(resource.RUSAGE_SELF)
        report = {'status':'completed_offline_geometry_draft', 'coordinate_frame':'original local map metres',
                  'input_points':len(points), 'corner_points':len(corner), 'surface_points':len(surface),
                  'output_points':len(points), 'removed_points':0, 'classification':classification,
                  'sections_total':len(records), 'sections_accepted':len(valid),
                  'interpolated_sections':sum(bool(r.get('interpolated')) for r in valid),
                  'accepted_width_percentiles_m':np.percentile(widths,[0,25,50,75,100]),
                  'branch_search':branch_diagnostics, 'old_segmentation_comparison':audit,
                  'products':products, 'effective_config':effective,
                  'process_resources':{'peak_rss_gib':usage.ru_maxrss/(1024**2),
                                       'cpu_seconds':usage.ru_utime+usage.ru_stime,
                                       'last_host_snapshot':guard.snapshot(),
                                       'gpu_inference_used':False},
                  'input_files_unchanged':True, 'elapsed_seconds':time.monotonic()-started,
                  'limitations':['Red includes unknown, not proven nonroad everywhere',
                                 'Curb/plane geometry has not been evaluated against surveyed ground truth',
                                 'No lane directions, regulatory elements, or online navigation validation',
                                 'Occluded or disconnected road sections may remain unknown; no points are synthesized']}
        atomic_json(output/'report.json', report)
        (output/'config_used.yaml').write_text(yaml.safe_dump(effective,allow_unicode=True,sort_keys=False))
        print('COMPLETE points=%d road=%d accepted_sections=%d'%(len(points),classification['road_points'],len(valid)),flush=True)


if __name__ == '__main__':
    try:
        main()
    except (GuardStopped, GuardResourceExceeded) as exc:
        raise SystemExit('Stopped safely: '+str(exc))

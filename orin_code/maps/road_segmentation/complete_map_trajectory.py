#!/usr/bin/env python3
"""Complete measured road/floor coverage from trajectory.pcd, preserving prior blue."""
from workspace_runtime import activate
ROOT = activate()
import argparse
import csv
from dataclasses import asdict
import json
import logging
from pathlib import Path
import resource
import time
import yaml
from resource_guard import ResourceGuard, GuardStopped, GuardResourceExceeded


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'outputs_trajectory')
    parser.add_argument('--stage', choices=('profiles','all'), default='all')
    args = parser.parse_args()
    output = args.output.resolve()
    if ROOT not in output.parents or output == ROOT/'outputs_geometry':
        raise ValueError('Use a separate output directory inside the workspace')
    output.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    baseline = ROOT/'outputs_geometry'
    old_payload = json.loads((baseline/'sections.json').read_text())
    resources = old_payload['config']['resources']
    started = time.monotonic()
    with ResourceGuard(resources) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_pipeline import MapTiles, route_stations, classify_original_points, inside_polygons, profile_at
        from geometry_products import verify_xyzrgb, create_geometry_products, write_section_previews
        from refine_map_geometry import atomic_json, signature
        from trajectory_geometry import complete_sections, CompletionConfig
        from trajectory_profile_repair import repair_profile

        maps = ROOT/'pcd2'
        map_paths = [maps/name for name in ('GlobalMap.pcd','CornerMap.pcd','SurfMap.pcd','transformations.pcd')]
        old_code = [ROOT/name for name in ('curb_geometry.py','geometry_pipeline.py','branch_geometry.py','refine_map_geometry.py')]
        if signature(map_paths+old_code, old_payload['config']) != old_payload['signature']:
            raise ValueError('Cached measured geometry no longer matches its source maps/code')
        trajectory_path = maps/'trajectory.pcd'
        review_path=ROOT/'trajectory_review_constraints.json'
        review=json.loads(review_path.read_text())
        input_paths = map_paths+[trajectory_path, baseline/'GlobalMap_XYZRGB.pcd',baseline/'labels.npz',baseline/'sections.json',review_path]
        stamps = {str(p):(p.stat().st_size,p.stat().st_mtime_ns) for p in input_paths}
        trajectory = read_pcd(trajectory_path)
        transform = read_pcd(maps/'transformations.pcd')
        if len(trajectory) != len(transform) or any(not np.array_equal(trajectory[k].view('<u4'),transform[k].view('<u4')) for k in ('x','y','z')):
            raise ValueError('Trajectory differs from cached profile stations; measured profiles must be regenerated')
        seeds = route_stations(trajectory)
        original = read_pcd(maps/'GlobalMap.pcd')
        points = original.view(np.float32).reshape(-1,4)
        corner_count = len(read_pcd(maps/'CornerMap.pcd'))
        with np.load(baseline/'labels.npz', allow_pickle=False) as archive:
            old_labels = archive['label']; old_confidence = archive['confidence']
        verify_xyzrgb(baseline/'GlobalMap_XYZRGB.pcd', original, old_labels, guard)
        print('INPUT original=%d trajectory=%d stations=%d baseline_blue=%d'%(len(points),len(trajectory),len(seeds),int((old_labels==2).sum())),flush=True)
        records = [dict(r) for r in old_payload['records'] if not r.get('branch')]
        if len(records) != len(seeds):
            raise ValueError('Cached route station count differs')
        for rec, seed in zip(records,seeds):
            if np.max(np.abs(np.asarray(rec['center'])-seed['center'])) > 1e-7 or np.max(np.abs(np.asarray(rec['forward'])-seed['forward'])) > 1e-7:
                raise ValueError('Cached profile frame differs from trajectory')
            rec['previously_excluded'] = bool(rec.get('excluded'))
            rec['excluded'] = False
        spatial = MapTiles(points, corner_count, guard)
        offsets = np.asarray([r['center'][2]-r['plane'][2] if r['plane'][2] is not None and r.get('central_support',0)>=80 else np.nan for r in records])
        median_offset = float(np.nanmedian(offsets))
        repairs=[]
        for index, rec in enumerate(records):
            if rec.get('valid'):
                continue
            near = offsets[max(0,index-10):min(len(records),index+11)]
            expected_offset = float(np.nanmedian(near)) if np.isfinite(near).any() else median_offset
            expected = rec['center'][2]-expected_offset
            u=np.asarray(rec['profile_u'],dtype=float)
            z=np.asarray(rec['profile_z'],dtype=float)
            support=np.asarray(rec['profile_support'],dtype=float)
            plane=np.asarray(rec['plane'],dtype=float)
            central=(np.abs(u)<=.51)&np.isfinite(z)&(support>=5)
            center_outlier=False
            if np.isfinite(plane).all():
                errors=np.full(len(u),np.inf)
                measured_center=(np.abs(u)<=.51)&np.isfinite(z)
                errors[measured_center]=np.abs(z[measured_center]-(plane[1]*u[measured_center]+plane[2]))
                center_outlier=bool(np.any(errors[measured_center]>.10))
                central &= errors<=.10
            else:
                central[:]=False
            if np.isfinite(plane).all() and abs(plane[2]-expected)<=.09 and central.sum()>=3 and not center_outlier:
                continue
            began=time.monotonic()
            surf,_ = spatial.query(rec['center'],19.)
            repaired = repair_profile(surf, rec, expected)
            records[index] = repaired
            repairs.append({'index':rec['index'],'pose_index':rec['pose_index'],'expected_ground_z':expected,'repair':repaired.get('profile_repair')})
            guard.checkpoint(time.monotonic()-began)
        config=CompletionConfig()
        last_checkpoint=[time.monotonic()]
        def completion_checkpoint():
            guard.checkpoint(time.monotonic()-last_checkpoint[0])
            last_checkpoint[0]=time.monotonic()
        completed=complete_sections(records,config,guard_callback=completion_checkpoint)
        narrow=[i for i,r in enumerate(completed) if r.get('trajectory_guided') and r.get('valid') and r['road_width']<3.]
        for index in narrow:
            began=time.monotonic()
            rec=records[index]
            near=offsets[max(0,index-10):min(len(records),index+11)]
            expected=rec['center'][2]-(float(np.nanmedian(near)) if np.isfinite(near).any() else median_offset)
            surf,_=spatial.query(rec['center'],19.)
            repaired=repair_profile(surf,rec,expected)
            if repaired.get('profile_repair',{}).get('success'):
                records[index]=repaired
            repairs.append({'index':rec['index'],'pose_index':rec['pose_index'],'trigger':'narrow_initial_surface',
                            'initial_width_m':completed[index]['road_width'],'expected_ground_z':expected,'repair':repaired.get('profile_repair')})
            guard.checkpoint(time.monotonic()-began)
        if narrow:
            last_checkpoint[0]=time.monotonic()
            completed=complete_sections(records,config,guard_callback=completion_checkpoint)
        for constraint in review['constraints']:
            rec=completed[constraint['station_index']]
            if rec['pose_index']!=constraint['pose_index'] or not rec.get('trajectory_guided'):
                raise ValueError('Reviewed ambiguity does not match the current trajectory/new section')
            side=constraint['side']; sign=1. if side=='left' else -1.
            old_bound=float(rec['road_'+side]); limit=float(constraint['maximum_extent_m'])
            rec['road_'+side]=sign*min(sign*old_bound,limit)
            rec['road_width']=rec['road_left']-rec['road_right']
            rec['boundary_sources'][side]='reviewed_ambiguous_ramp_prior'
            rec['review_ambiguity']={'kind':'lateral_surface_semantics_ambiguous','previous_bound_m':old_bound,
                                     'selected_bound_m':rec['road_'+side],'measured_surface':True,
                                     'confirmed_full_road_width':False,'evidence':review['evidence']}
            rec['confidence']=min(rec['confidence'],.5)
        # The user's latest instruction includes flat plaza/passage along the
        # path. Previously excluded polygons now annotate scene type only.
        for rec in completed:
            rec['excluded']=False
        effective={'trajectory':asdict(config),'resources':resources,'include_previous_plaza_and_passage':True,
                   'prior_blue_locked':True,'point_height_tolerance_m':.08,'boundary_inset_m':.10,
                   'ground_offset_median_m':median_offset,'station_step_m':1.,'curb':old_payload['config']['curb'],
                   'reviewed_ambiguity_constraints':review}
        code=[ROOT/n for n in ('complete_map_trajectory.py','trajectory_geometry.py','trajectory_profile_repair.py','geometry_pipeline.py')]
        fingerprint=signature(input_paths+code,effective)
        atomic_json(output/'sections.json',{'signature':fingerprint,'config':effective,'records':completed,'profile_repairs':repairs,'source_geometry_signature':old_payload['signature']})
        valid=[r for r in completed if r.get('valid')]
        print('SURFACES %d/%d repairs=%d'%(len(valid),len(completed),len(repairs)),flush=True)
        write_section_previews(completed,output,guard)
        if args.stage=='profiles':
            return
        labels,confidence,raw_provenance,classification=classify_original_points(points,spatial,completed,[],guard)
        # A prior-limited lateral extent is not evidence of non-road beyond it.
        # Keep those nearby red points explicitly unknown in auxiliary labels.
        prior_unknown=0
        for rec in completed:
            sources=rec.get('boundary_sources',{})
            weak=[side for side in ('left','right') if 'prior' in sources.get(side,'')]
            if not rec.get('trajectory_guided') or not rec.get('valid') or not weak:
                continue
            began=time.monotonic()
            center=np.asarray(rec['center']); f=np.asarray(rec['forward']); l=np.asarray(rec['lateral'])
            ids=spatial.indices(center,max(abs(rec['road_left']),abs(rec['road_right']))+2.)
            delta=points[ids,:2]-center[:2]
            s=delta[:,0]*f[0]+delta[:,1]*f[1]; u=delta[:,0]*l[0]+delta[:,1]*l[1]
            outside=np.zeros(len(ids),dtype=bool)
            for side in weak:
                edge=rec['road_'+side]
                outside |= ((u>edge)&(u<=edge+1.)) if side=='left' else ((u<edge)&(u>=edge-1.))
            uncertain=ids[(np.abs(s)<=.65)&outside&(labels[ids]==1)]
            labels[uncertain]=0; confidence[uncertain]=0
            prior_unknown+=len(uncertain)
            guard.checkpoint(time.monotonic()-began)
        classification['prior_boundary_points_reverted_to_unknown']=prior_unknown
        classification['nonroad_points']=int((labels==1).sum())
        classification['unknown_points']=int((labels==0).sum())
        retained=old_labels==2
        labels[retained]=2; confidence[retained]=old_confidence[retained]
        provenance=np.zeros(len(points),dtype=np.uint8)
        provenance[labels==2]=2; provenance[(labels==2)&(raw_provenance==2)]=3
        provenance[retained]=1
        scene=np.zeros(len(points),dtype=np.uint8)
        polygons=old_payload['config'].get('exclusion_polygons',[])
        for first in range(0,len(points),100000):
            began=time.monotonic(); last=min(first+100000,len(points))
            region=inside_polygons(points[first:last,:2],polygons)
            local=scene[first:last]; local[(labels[first:last]==2)&region]=3
            local[(labels[first:last]==2)&~region]=2
            local[retained[first:last]]=1
            guard.checkpoint(time.monotonic()-began)
        assert np.all(labels[retained]==2)
        with (output/'labels.partial').open('wb') as stream:
            np.savez(stream,label=labels,confidence=confidence,geometry_provenance=provenance,scene_kind=scene,
                     label_names=np.asarray(['unknown_red','non_surface_red','selected_surface_blue']),
                     provenance_names=np.asarray(['not_blue','preserved_previous_blue','trajectory_surface_model','previous_short_curb_gap_model']),
                     scene_names=np.asarray(['not_blue','previous_confirmed','trajectory_road_surface','trajectory_plaza_or_passage']),
                     source_index_rule=np.asarray('Original GlobalMap row index; every point retained'))
        (output/'labels.partial').replace(output/'labels.npz')
        coverage=[]
        for rec in completed:
            began=time.monotonic()
            center=np.asarray(rec['center']); f=np.asarray(rec['forward']); l=np.asarray(rec['lateral'])
            ids=spatial.indices(center,1.5)
            d=points[ids,:2]-center[:2]; s=d[:,0]*f[0]+d[:,1]*f[1];u=d[:,0]*l[0]+d[:,1]*l[1]
            take=(np.abs(s)<=.5)&(np.abs(u)<=.75)
            ids,s,u=ids[take],s[take],u[take]
            z=profile_at(rec,u,s)
            floor=np.zeros(len(ids),dtype=bool); finite=np.isfinite(z)
            floor[finite]=np.abs(points[ids[finite],2]-z[finite])<=.08
            coverage.append({'index':rec['index'],'pose_index':rec['pose_index'],'s_m':rec['s'],'valid':bool(rec.get('valid')),
                             'width_m':rec.get('road_width'),'previous_plaza':bool(rec.get('previously_excluded')),
                             'measured_center_floor_points':int(floor.sum()),'before_blue_center_floor':int((floor&(old_labels[ids]==2)).sum()),
                             'after_blue_center_floor':int((floor&(labels[ids]==2)).sum()),'reason':rec.get('reason')})
            guard.checkpoint(time.monotonic()-began)
        atomic_json(output/'trajectory_coverage.json',coverage)
        with (output/'trajectory_coverage.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(coverage[0]));writer.writeheader();writer.writerows(coverage)
        from geometry_quality import compare_geometry
        quality=compare_geometry(points,spatial,completed,labels,old_labels,guard)
        quality['boundary_interpretation']='Legacy *_curbs fields refer to selected local surface boundaries here. New trajectory-guided boundaries may use a neighborhood or open-space prior, not verified paired curbs.'
        atomic_json(output/'quality_review.json',quality)
        del spatial
        print('EXPORT blue=%d added=%d'%(int((labels==2).sum()),int(((labels==2)&~retained).sum())),flush=True)
        products=create_geometry_products(original,labels,confidence,completed,output,guard,baseline/'labels.npz')
        after={str(p):(p.stat().st_size,p.stat().st_mtime_ns) for p in input_paths}
        if stamps!=after:
            raise RuntimeError('An input changed during completion')
        usage=resource.getrusage(resource.RUSAGE_SELF)
        counts={'blue':int((labels==2).sum()),'red':int((labels!=2).sum()),'unknown':int((labels==0).sum()),'non_surface':int((labels==1).sum()),
                'preserved_previous_blue':int(retained.sum()),'added_blue':int(((labels==2)&~retained).sum()),'blue_plaza_or_passage':int((scene==3).sum())}
        report={'status':'completed_trajectory_guided_surface_draft','input_points':len(points),'output_points':len(points),'counts':counts,
                'trajectory_poses':len(trajectory),'stations':len(completed),'valid_stations':len(valid),
                'before_center_floor_covered_stations':sum(r['before_blue_center_floor']>0 for r in coverage),
                'after_center_floor_covered_stations':sum(r['after_blue_center_floor']>0 for r in coverage),
                'uncovered_stations':[r for r in coverage if r['after_blue_center_floor']==0],
                'preserved_blue_verified':True,'inputs_and_previous_outputs_unchanged':True,'trajectory_matches_cached_profile_xyz':True,
                'review_ambiguity_station_indices':[r['index'] for r in completed if r.get('review_ambiguity')],
                'effective_config':effective,'profile_repairs':repairs,'classification_before_preserving_baseline':classification,'products':products,
                'elapsed_seconds':time.monotonic()-started,'peak_rss_gib':usage.ru_maxrss/(1024**2),'cpu_seconds':usage.ru_utime+usage.ru_stime,
                'limitations':['Coverage measures points near the recorded trajectory, not unvisited branches or an accuracy score.',
                               'Blue now includes traversed flat plaza/pedestrian surfaces by explicit user request.',
                               'Estimated outer bounds are weaker than previously measured paired curbs; inspect local boundaries.',
                               'No synthetic points, lane direction, markings, traffic rules, or navigation certification.']}
        atomic_json(output/'report.json',report)
        (output/'config_used.yaml').write_text(yaml.safe_dump(effective,allow_unicode=True,sort_keys=False))
        print('COMPLETE blue=%d coverage=%d/%d preserved=%d'%(counts['blue'],report['after_center_floor_covered_stations'],len(coverage),counts['preserved_previous_blue']),flush=True)


if __name__=='__main__':
    try:
        main()
    except (GuardStopped,GuardResourceExceeded) as exc:
        raise SystemExit('Stopped safely: '+str(exc))

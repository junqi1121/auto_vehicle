"""Export auditable, conservative local road-map products."""
import json
import time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from pcd_io import read_pcd,write_colored_pcd,write_plain_pcd
from road_geometry import segment_road


def export_map(points, poses, evidence, records, config, guard):
    output=Path(config['output'])
    last=[time.monotonic()]
    def checkpoint():
        now=time.monotonic()
        guard.checkpoint(max(0.,now-last[0]))
        last[0]=time.monotonic()
    print('GEOMETRY begin',flush=True)
    corner_count=len(read_pcd(Path(config['maps'])/'CornerMap.pcd'))
    geometry_config=dict(config.get('geometry',{}))
    geometry_config['surface_start_index']=corner_count
    geometry=segment_road(points,poses.xyz,visual=evidence,
                          config=geometry_config,
                          exclusion_polygons=config.get('exclusion_polygons',[]),
                          guard=checkpoint)
    fc=config['fusion']
    observations=evidence['observations']
    removed=(observations>=fc.get('min_removal_observations',3)) & (evidence['remove_support']>=fc.get('min_removal_observations',3))
    removed &= evidence['removable']>=fc['removable_probability']
    removed &= evidence['remove_support']>=0.7*observations
    removed &= evidence['static_support']==0
    removed &= ~geometry['ground_mask']
    candidates=np.flatnonzero(removed)
    if len(candidates):
        # Extra protection against image false positives on crowns, roofs,
        # overhead structures, and ground. No inferred ground is synthesized.
        tree=cKDTree(poses.xyz[:,:2])
        for first in range(0,len(candidates),100000):
            ids=candidates[first:first+100000]
            _,nearest=tree.query(points[ids,:2],k=1)
            height=points[ids,2]-(poses.xyz[nearest,2]-2.05)
            removed[ids] &= (height>0.18)&(height<3.0)
            checkpoint()
    keep=~removed
    road=geometry['road_mask'] & keep
    print('CLASSIFICATION road=%d removed=%d total=%d'%(road.sum(),removed.sum(),len(points)),flush=True)
    labels=np.zeros(len(points),dtype=np.uint8)
    labels[observations>0]=1
    labels[road]=2
    labels[removed]=3
    # Array row is the original GlobalMap point index; no lossy reordering.
    with (output/'labels.partial').open('wb') as stream:
        np.savez(stream,label=labels,road_confidence=geometry['confidence'],
                 observations=observations,removable_probability=evidence['removable'],
                 remove_support=evidence['remove_support'],static_support=evidence['static_support'],
                 label_names=np.asarray(['unknown','observed_not_confirmed_road','road','removed_semantic']),
                 source_index_rule=np.asarray('array row equals original GlobalMap index'))
    (output/'labels.partial').replace(output/'labels.npz')
    checkpoint()
    count=write_colored_pcd(output/'GlobalMap_road_blue.pcd',points,keep,road,guard=guard)
    road_count=write_colored_pcd(output/'road_only.pcd',points,road,road,guard=guard)
    removed_count=write_colored_pcd(output/'removed_objects.pcd',points,removed,color=(255,0,0),guard=guard)
    write_plain_pcd(output/'CornerMap_clean.pcd',points[:corner_count],keep[:corner_count],guard=guard)
    write_plain_pcd(output/'SurfMap_clean.pcd',points[corner_count:],keep[corner_count:],guard=guard)
    from map_products import create_products
    products=create_products(points,poses.xyz,road,removed,geometry,output,guard=guard)
    # Reading back catches header/layout/count errors. Check samples against
    # the exact original records, not only the writer's bookkeeping.
    result=read_pcd(output/'GlobalMap_road_blue.pcd')
    indices=np.flatnonzero(keep)
    sample=np.unique(np.linspace(0,max(0,len(result)-1),min(1000,len(result))).astype(int))
    assert len(result)==count==len(points)-removed_count
    for col,name in enumerate(['x','y','z','intensity']):
        assert np.array_equal(result[name][sample],points[indices[sample],col])
    rgb=result['rgb'][sample].view(np.uint32)
    sampled_road=road[indices[sample]]
    assert np.all(rgb[sampled_road]==255)
    road_result=read_pcd(output/'road_only.pcd')
    assert len(road_result)==road_count and np.all(road_result['rgb'].view(np.uint32)==255)
    valid=[r for r in records if r['valid']]
    fusion_frames=json.loads((output/'fusion_frames.json').read_text())
    report={
        'status':'offline_draft_not_integrated_with_live_navigation',
        'map_level':'road_surface_semantic_map_not_lane_level_regulatory_hdmap',
        'coordinate_frame':'original_mapping_local_metric_frame; online TF unverified',
        'input_points':len(points),'kept_points':count,'road_points':road_count,
        'removed_points':removed_count,'observed_points':int((observations>0).sum()),
        'repeatedly_observed_points':int((observations>=2).sum()),
        'source_keyframes_total':len(poses.times),'keyframes_selected':len(records),
        'keyframes_paired':len(valid),'keyframes_used':sum(bool(r['usable']) for r in fusion_frames),
        'skipped_frames':[{'index':r['index'],'reason':r.get('reason')} for r in records if not r['valid']],
        'calibration_status':config['calibration']['status'],
        'deletion_policy':'at least 3 high-confidence consistent views; static-class veto; protect ground and high structures',
        'temporal_deletion_enabled':False,
        'geometry_parameters':geometry['diagnostics'].get('config',{}),
        'geometry_statistics':{key:geometry['diagnostics'].get(key) for key in
            ['ground_point_count','seed_cell_count','seed_distance_rejected_count','estimated_working_bytes']},
        'limitations':['No synthetic ground behind unobserved occluders',
                       'Camera blind spots and uncertain people/vehicles remain',
                       'Conservative road seeds require visual confirmation near the driven trajectory; distant side roads may remain unknown',
                       'Historical camera calibration; qualitative projection checks, not survey-grade validation',
                       'No lane directions, traffic rules, geodetic registration or live localization regression test'],
        'resource_policy':config['resources'],'verification':'PCD readback, sampled exact XYZI, counts, pure blue road RGB passed',
        'products':products,
    }
    (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    import yaml
    (output/'config_used.yaml').write_text(yaml.safe_dump(config,allow_unicode=True,sort_keys=False))
    print('COMPLETE '+json.dumps({k:report[k] for k in ['input_points','kept_points','road_points','removed_points','keyframes_used']}),flush=True)

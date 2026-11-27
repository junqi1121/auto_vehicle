#!/usr/bin/env python3
"""Export measured map correction and a separately marked inferred road layer."""
from workspace_runtime import activate
ROOT=activate()
import datetime
import json
import logging
import resource
import time
from resource_guard import ResourceGuard


def dump(path, value):
    path.write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')


def inference_product(out, points, labels, surface, config, guard):
    import numpy as np
    from scipy.spatial import cKDTree
    from parked_road_surface import inside_road
    from geometry_products import _header
    from pcd_io import read_pcd
    began=time.monotonic()
    step=config['inference_grid_m']; ys=np.arange(config['y_range'][0],config['y_range'][1]+step*.1,step)
    # Parametric rows follow the two straight curbs and never project outside.
    left=np.polyval(config['left_x_from_y'],ys)+config['curb_inset_m']+.02
    right=np.polyval(config['right_x_from_y'],ys)-config['curb_inset_m']-.02
    columns=int(np.ceil(np.max(right-left)/step))+1
    fraction=np.linspace(0,1,columns)
    gx=left[:,None]+(right-left)[:,None]*fraction
    gy=np.repeat(ys[:,None],columns,axis=1)
    xy=np.column_stack((gx.ravel(),gy.ravel())); z=surface.predict(xy)
    all_grid=np.column_stack((xy,z))
    measured=points[labels==2,:3]
    distance,_=cKDTree(measured[:,:2]).query(xy)
    hole=inside_road(xy,config)&(distance>config['inference_measured_distance_m'])
    inferred=all_grid[hole].astype('<f4')
    dtype=np.dtype([(n,'<f4') for n in ['x','y','z','rgb']])
    record=np.zeros(len(inferred),dtype=dtype)
    for k,n in enumerate(['x','y','z']): record[n]=inferred[:,k]
    rgb=config['inferred_color_rgb']; packed=(int(rgb[0])<<16)|(int(rgb[1])<<8)|int(rgb[2])
    record['rgb'].view('<u4')[:]=packed
    path=out/'Inferred_Road_Surface.pcd'; temporary=path.with_suffix('.pcd.partial')
    with temporary.open('wb') as stream:
        stream.write(_header(len(record)));record.tofile(stream)
    actual=read_pcd(temporary)
    assert np.array_equal(actual.view('<u4'),record.view('<u4'))
    assert inside_road(inferred[:,:2],config).all()
    actual_distance,_=cKDTree(measured[:,:2]).query(inferred[:,:2])
    assert np.all(actual_distance>config['inference_measured_distance_m']-2.e-5)
    assert np.max(np.abs(inferred[:,2]-surface.predict(inferred[:,:2])))<2.e-5
    del actual;temporary.replace(path)
    np.savez(out/'inferred_road_provenance.npz',xyz=inferred,
             source_index=np.full(len(inferred),-1,np.int64),
             is_inferred=np.ones(len(inferred),bool),nearest_measured_blue_xy_m=actual_distance,
             method=np.asarray('Local measured quadratic road/camber interpolation inside reviewed straight curbs'),
             occupancy_note=np.asarray('Static road geometry hypothesis beneath occlusions; not current obstacle-free evidence'))
    faces=[]
    for row in range(len(ys)-1):
        for col in range(columns-1):
            a=row*columns+col;b=a+1;c=a+columns;d=c+1
            faces.extend([(a,b,d),(a,d,c)])
    # Entire modeled corridor, clearly separate from the measured PCD.
    with (out/'Inferred_Road_Model.ply').open('w') as stream:
        stream.write('ply\nformat ascii 1.0\ncomment INFERRED road geometry; not measured points\n')
        stream.write('element vertex %d\nproperty float x\nproperty float y\nproperty float z\n'%len(all_grid))
        stream.write('element face %d\nproperty list uchar int vertex_indices\nend_header\n'%len(faces))
        for p in all_grid: stream.write('%.6f %.6f %.6f\n'%tuple(p))
        for face in faces: stream.write('3 %d %d %d\n'%face)
    guard.checkpoint(time.monotonic()-began)
    return inferred,dict(inferred_points=len(inferred),color_rgb=rgb,grid_spacing_m=step,
                         source_indices_all_minus_one=True,actual_measured_points_in_layer=0,
                         minimum_nearest_measured_xy_distance_m=float(actual_distance.min()),
                         maximum_nearest_measured_xy_distance_m=float(actual_distance.max()),
                         mesh_vertices=len(all_grid),mesh_faces=len(faces),
                         approximate_hole_area_m2=float(len(inferred)*step*step),
                         interpretation='Separate inferred static road surface, not an assertion of current free space')


def render_completion(out,p,before,after,old_remove,remove,inferred,config,guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    began=time.monotonic()
    fig,axes=plt.subplots(1,3,figsize=(13,12))
    from parked_road_surface import road_coordinates
    visible=((p[:,1]>-55)&(p[:,1]<-6)&(p[:,0]>-150)&(p[:,0]<-136)&(p[:,2]>.35)&(p[:,2]<2.5))
    for column,(lab,deleted,title) in enumerate(zip([before,after,after],[old_remove,remove,remove],
                                                 ['Before','Measured map after recovery','Measured + inferred (cyan)'])):
        for blue,color in [(False,'red'),(True,'blue')]:
            hit=visible&~deleted&((lab==2)==blue)
            axes[column].scatter(p[hit,0],p[hit,1],c=color,s=.6,alpha=.6,rasterized=True)
        if column==2:
            axes[column].scatter(inferred[:,0],inferred[:,1],c='#00baba',s=2.5,rasterized=True)
        ax=axes[column]
        y=np.asarray(config['y_range'])
        for key in ['left_x_from_y','right_x_from_y']:ax.plot(np.polyval(config[key],y),y,c='limegreen',lw=1)
        ax.scatter([-145.7916595],[-49.9911604],s=45,marker='*',c='yellow',edgecolors='black',zorder=5)
        ax.set_xlim(-150,-136);ax.set_ylim(-55,-6);ax.set_aspect('equal');ax.grid(alpha=.2)
        ax.set_title(title,fontsize=9);ax.set_xlabel('Map X [m]');ax.set_ylabel('Map Y [m]')
    fig.tight_layout();fig.savefig(out/'road_completion_before_after.png',dpi=150);plt.close(fig)
    guard.checkpoint(time.monotonic()-began)


def main():
    out=ROOT/'outputs_parked_road'; full_dir=out/'full';full_dir.mkdir(exist_ok=True)
    baseline=ROOT/'outputs_lawn_boundary'; old_clean=ROOT/'outputs_road_height_clean'
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    started=time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from geometry_products import _write_and_verify
        from road_cleanup_products import write_clean_subset
        from parked_road_surface import ParkedRoadSurface,inside_road
        paths=[ROOT/'pcd2/GlobalMap.pcd',baseline/'GlobalMap_XYZRGB.pcd',baseline/'labels.npz',
               old_clean/'removal_mask.npy',old_clean/'GlobalMap_XYZRGB_clean.pcd',
               out/'local_decisions.npz',out/'road_model.npz',ROOT/'parked_road_constraint.json',
               ROOT/'parked_road_surface.py',ROOT/'export_parked_road.py']
        def stamps():return {str(p.relative_to(ROOT)):[p.stat().st_size,p.stat().st_mtime_ns] for p in paths}
        initial=stamps();dump(out/'export_input_stamps.json',initial)
        config=json.loads((ROOT/'parked_road_constraint.json').read_text())
        with np.load(out/'roi.npz') as a:p=a['points'];roi_ids=a['source_indices']
        with np.load(out/'local_decisions.npz') as a:
            ids=a['source_indices'];before=a['before'];after=a['after'];local_remove=a['remove'];old_remove=a['previous_removed'];inside=a['inside']
        assert np.array_equal(ids,roi_ids)
        assert np.array_equal(inside,inside_road(p[:,:2],config))
        changed=after!=before
        assert np.all(before[changed]!=2) and np.all(after[changed]==2)
        assert not np.any(changed&~inside)
        assert np.array_equal(local_remove[~inside],old_remove[~inside])
        assert np.array_equal(old_remove&~local_remove,changed&old_remove)
        original=read_pcd(paths[0]); original_points=original.view('<f4').reshape(-1,4)
        assert np.array_equal(original_points[ids].view('<u4'),p.view('<u4'))
        with np.load(baseline/'labels.npz') as a:arrays={k:a[k] for k in a.files}
        assert np.array_equal(arrays['label'][ids],before)
        old_labels=arrays['label'].copy();arrays['label'][ids]=after
        changed_ids=ids[changed]
        arrays['confidence'][changed_ids]=.8
        provenance_code=len(arrays['provenance_names']);scene_code=len(arrays['scene_names'])
        arrays['geometry_provenance'][changed_ids]=provenance_code
        arrays['scene_kind'][changed_ids]=scene_code
        arrays['provenance_names']=np.r_[arrays['provenance_names'],np.asarray(['parked_road_measured_surface'])]
        arrays['scene_names']=np.r_[arrays['scene_names'],np.asarray(['reviewed_straight_parking_corridor'])]
        recovery=np.zeros(len(original),np.uint8);recovery[changed_ids]=1
        arrays['parked_road_recovery']=recovery
        arrays['parked_road_recovery_names']=np.asarray(['unchanged','measured_ground_recovered'])
        removal=np.load(old_clean/'removal_mask.npy'); previous_removal=removal.copy()
        assert np.array_equal(removal[ids],old_remove)
        removal[ids]=local_remove
        for first in range(0,len(original),100000):
            began=time.monotonic();last=first+100000
            assert np.array_equal(arrays['label'][first:last]!=old_labels[first:last],recovery[first:last]>0)
            assert not np.any(removal[first:last]&(arrays['label'][first:last]==2))
            guard.checkpoint(time.monotonic()-began)
        full_verification,_,_,_=_write_and_verify(full_dir/'GlobalMap_XYZRGB.pcd',original,arrays['label'],arrays['confidence'],guard)
        with (full_dir/'labels.npz').open('wb') as stream:np.savez(stream,**arrays)
        dump(full_dir/'verification.json',full_verification)
        colored=read_pcd(full_dir/'GlobalMap_XYZRGB.pcd')
        clean_verification=write_clean_subset(colored,arrays['label'],removal,out,guard,full_dir)
        model=ParkedRoadSurface.__new__(ParkedRoadSurface);model.config=config
        with np.load(out/'road_model.npz') as a:model.stations=a['stations'];model.coefficients=a['coefficients']
        inferred,inference_report=inference_product(out,p,after,model,config,guard)
        render_completion(out,p,before,after,old_remove,local_remove,inferred,config,guard)
        assert stamps()==initial
        usage=resource.getrusage(resource.RUSAGE_SELF)
        report=dict(status='completed_straight_road_occlusion_recovery',config=config,
                    original_points=len(original),old_blue=int((old_labels==2).sum()),new_blue=int((arrays['label']==2).sum()),
                    measured_ground_added_blue=int(changed.sum()),previously_removed_ground_restored=int((old_remove&changed).sum()),
                    additionally_removed_red=int((removal&~previous_removal).sum()),total_removed_red=int(removal.sum()),
                    all_original_blue_retained=True,changes_outside_finite_corridor=0,original_xyz_unchanged=True,
                    full_original_point_map=str(full_dir/'GlobalMap_XYZRGB.pcd'),
                    cleaned_measured_map=str(out/'GlobalMap_XYZRGB_clean.pcd'),
                    inferred_points_layer=str(out/'Inferred_Road_Surface.pcd'),
                    clean_verification=clean_verification,inference=inference_report,
                    historical_input_files_unchanged=True,elapsed_seconds=time.monotonic()-started,
                    peak_rss_gib=usage.ru_maxrss/(1024**2),completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    limits=['Inferred cyan road points are separate from all measured map points.',
                            'A static road surface under parked cars does not establish current free space.',
                            'No repairs are applied outside the reviewed Y=-53..-8 m corridor.'])
        dump(out/'report.json',report)
        print(json.dumps(report),flush=True)


if __name__=='__main__':main()

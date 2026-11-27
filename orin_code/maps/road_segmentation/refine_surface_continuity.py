#!/usr/bin/env python3
"""Replace radial section gaps with a measured continuous local road surface."""
from workspace_runtime import activate
ROOT=activate()
import argparse
import datetime
import json
import logging
import resource
import time
from resource_guard import ResourceGuard


def save_json(path, value):
    partial=path.with_name(path.name+'.partial')
    partial.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    partial.replace(path)


def classify_local(points, before, surface, config, guard):
    import numpy as np
    from geometry_pipeline import inside_polygons
    from map_surface_grid import boundary_distance
    from curved_curb_barrier import project_curved_curb
    result=before.copy(); reason=np.zeros(len(points),np.uint8)
    floor=np.full(len(points),np.nan); distance=np.full(len(points),np.nan)
    scope_all=np.zeros(len(points),bool); inside_all=scope_all.copy()
    polygon=config['road_polygon_xy']
    margin=float(config.get('curb_inset_m',.20))
    tolerance=float(config.get('height_tolerance_m',.065))
    for first in range(0,len(points),25000):
        began=time.monotonic(); last=min(first+25000,len(points))
        p=points[first:last]; prior=before[first:last]
        scope=inside_polygons(p[:,:2],[config['scope_polygon_xy']])
        inside=inside_polygons(p[:,:2],[polygon])
        near_edge=boundary_distance(p[:,:2],polygon)
        pred=surface.query(p[:,:2],layer_conflict=.12)
        z=pred['z']; dz=np.zeros(len(p))
        finite=np.isfinite(z)
        dz[finite]=p[finite,2]-z[finite]
        interior=scope & inside & (near_edge>=margin)
        low=interior & pred['support'] & (np.abs(dz)<=tolerance)
        # An unobserved connection only limits additions; it is not a hard
        # curb and cannot by itself revoke an inherited blue label.
        for connection in config.get('uncertain_curb_polylines_nonroad_right',[]):
            connection_projection=project_curved_curb(p[:,:2],connection)
            low &= ~(connection_projection['in_range'] &
                     (connection_projection['distance'] < float(config.get('uncertain_curb_inset_m',.4))))
        added=low & (prior!=2)
        # Revoke old false-blue rays reaching onto a measured raised sidewalk.
        verified_edge=np.zeros(len(p),bool)
        for curb in config.get('verified_curb_polylines_nonroad_right',[]):
            curb_projection=project_curved_curb(p[:,:2],curb)
            verified_edge |= (curb_projection['in_range'] &
                              (curb_projection['signed_distance'] >= -margin) &
                              (curb_projection['distance'] <= float(config.get('max_boundary_distance_m',3.))))
        beyond=scope & ~inside & verified_edge & (prior==2)
        edge=scope & inside & (near_edge<margin) & verified_edge & (prior==2)
        reject_tolerance=float(config.get('existing_blue_reject_tolerance_m',.12))
        elevated=interior & pred['support'] & (dz>reject_tolerance) & (prior==2)
        below=interior & pred['support'] & (dz < -reject_tolerance) & (prior==2)
        # These specific contested platform regions require a separate raw
        # height review. Their missing curb is not upgraded to a hard barrier:
        # inherited blue becomes unknown (red), never confirmed nonroad.
        uncertain_platform=np.zeros(len(p),bool)
        reviewed_connections=config.get('reviewed_uncertain_platform_connections_nonroad_right',[])
        reviewed_distances=config.get('uncertain_platform_review_distances_m')
        if reviewed_distances is not None and len(reviewed_distances)!=len(reviewed_connections):
            raise ValueError('Each reviewed platform connection needs one review distance')
        for connection_index,connection in enumerate(reviewed_connections):
            projection=project_curved_curb(p[:,:2],connection)
            review_distance=float(reviewed_distances[connection_index] if reviewed_distances is not None
                                  else config.get('uncertain_platform_review_distance_m',2.5))
            uncertain_platform |= (projection['in_range'] &
                (projection['signed_distance']>=0.) &
                (projection['distance']<=review_distance))
        uncertain_platform &= scope & ~inside & (prior==2) & ~beyond
        lab=result[first:last]; why=reason[first:last]
        lab[added]=2; why[added]=1
        lab[beyond]=1; why[beyond]=2
        lab[edge]=0; why[edge]=3
        lab[elevated]=1; why[elevated]=4
        lab[below]=0; why[below]=5
        lab[uncertain_platform]=0; why[uncertain_platform]=6
        floor[first:last]=z; distance[first:last]=near_edge
        scope_all[first:last]=scope; inside_all[first:last]=inside
        guard.checkpoint(time.monotonic()-began)
    return result,reason,floor,distance,scope_all,inside_all


def coverage_review(p,before,after,z,inside,distance,config):
    import numpy as np
    # Denominator uses existing measured interior floor points, never empty XY.
    residual=np.full(len(p),np.inf)
    finite=np.isfinite(z)
    residual[finite]=np.abs(p[finite,2]-z[finite])
    floor=inside & (distance>=.4) & finite & (residual<=config['height_tolerance_m'])
    bounds=config.get('review_fan_bounds',[-151,-125,148,166])
    fan=floor & (p[:,0]>=bounds[0]) & (p[:,0]<=bounds[1]) & (p[:,1]>=bounds[2]) & (p[:,1]<=bounds[3])
    reports={}
    for name,mask in [('measured_road_interior',floor),('reported_radial_fan',fan)]:
        ids=np.flatnonzero(mask)
        cells=np.floor(p[ids,:2]/.35).astype(np.int64)
        _, inverse=np.unique(cells,axis=0,return_inverse=True)
        n=int(inverse.max()+1) if len(inverse) else 0
        old=np.bincount(inverse[before[ids]==2],minlength=n)>0
        new=np.bincount(inverse[after[ids]==2],minlength=n)>0
        reports[name]={'measured_floor_points':len(ids),'before_blue':int((before[ids]==2).sum()),
                       'after_blue':int((after[ids]==2).sum()),'occupied_measured_floor_cells':n,
                       'before_cells_with_blue':int(old.sum()),'after_cells_with_blue':int(new.sum()),
                       'before_floor_cells_without_blue':int((~old).sum()),
                       'after_floor_cells_without_blue':int((~new).sum())}
    reports['interpretation']='Coverage of existing points consistent with independently fitted local geometry, not ground-truth semantic accuracy. Empty raw LiDAR cells are excluded.'
    return reports


def render_local(out,p,before,after,reason,z,config,guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    began=time.monotonic()
    polygon=np.asarray(config['road_polygon_xy'])
    bounds=config.get('view_bounds',[-155,-116,141,170])
    view_z=config.get('view_z_range',[.5,2.])
    low=(p[:,2]>view_z[0])&(p[:,2]<view_z[1])
    fig,axes=plt.subplots(1,3,figsize=(18,7))
    for ax,labels,title in zip(axes[:2],[before,after],['Before: separated radial strips','After: measured continuous road surface']):
        red=low&(labels!=2); blue=low&(labels==2)
        ax.scatter(p[red,0],p[red,1],s=.4,c='red',alpha=.4,rasterized=True)
        ax.scatter(p[blue,0],p[blue,1],s=.4,c='blue',alpha=.6,rasterized=True)
        ax.set_title(title)
    ax=axes[2]; ax.scatter(p[low,0],p[low,1],s=.3,c='silver',alpha=.4,rasterized=True)
    add=reason==1; remove=reason>1
    ax.scatter(p[add,0],p[add,1],s=.7,c='blue',label='Added measured floor',rasterized=True)
    ax.scatter(p[remove,0],p[remove,1],s=2,c='darkorange',label='Corrected previous blue',rasterized=True)
    ax.set_title('Changed labels only'); ax.legend(fontsize=8)
    for ax in axes:
        if config.get('uncertain_curb_polylines_nonroad_right'):
            ax.plot(np.r_[polygon[:,0],polygon[0,0]],np.r_[polygon[:,1],polygon[0,1]],c='gray',ls=':',lw=.7)
            for chain in config.get('verified_curb_polylines_nonroad_right',[]):
                chain=np.asarray(chain); ax.plot(chain[:,0],chain[:,1],c='limegreen',lw=1.1)
            for chain in config['uncertain_curb_polylines_nonroad_right']:
                chain=np.asarray(chain); ax.plot(chain[:,0],chain[:,1],c='darkorange',ls='--',lw=1.)
        else:
            ax.plot(np.r_[polygon[:,0],polygon[0,0]],np.r_[polygon[:,1],polygon[0,1]],c='limegreen',lw=1)
        xy=np.asarray(config['reported_pose_xy']); angle=np.radians(config['reported_pose_yaw_degrees'])
        ax.scatter([xy[0]],[xy[1]],s=70,marker='*',c='yellow',edgecolors='black',zorder=5)
        ax.arrow(xy[0],xy[1],2*np.cos(angle),2*np.sin(angle),color='black',width=.06,zorder=4)
        ax.set_xlim(bounds[:2]); ax.set_ylim(bounds[2:]); ax.set_aspect('equal');ax.grid(alpha=.15)
        ax.set_xlabel('Map X [m]'); ax.set_ylabel('Map Y [m]')
    fig.tight_layout();fig.savefig(out/'surface_continuity_before_after.png',dpi=160);plt.close(fig)
    guard.checkpoint(time.monotonic()-began)
    began=time.monotonic()
    cuts=config.get('cross_section_x',[-146.,-140.,-134.,-128.])
    y_limits=config.get('cross_section_y_limits',[145,169])
    z_limits=config.get('cross_section_z_limits',[.65,1.85])
    fig,axes=plt.subplots(len(cuts),2,figsize=(13,3.5*len(cuts)),squeeze=False)
    for row,x in enumerate(cuts):
        take=(np.abs(p[:,0]-x)<.30)&(p[:,1]>y_limits[0])&(p[:,1]<y_limits[1])&low
        for col,lab in enumerate([before,after]):
            ax=axes[row,col]; ids=np.flatnonzero(take)
            ax.scatter(p[ids,1],p[ids,2],c=np.where(lab[ids]==2,'blue','red'),s=4,alpha=.6)
            supported=ids[np.isfinite(z[ids])]
            ax.scatter(p[supported,1],z[supported],c='black',s=.4,alpha=.3,label='Measured local floor')
            ax.set_xlim(y_limits); ax.set_ylim(z_limits);ax.grid(alpha=.2)
            ax.set_title(('Before' if col==0 else 'After')+' X=%.1f +/-0.30 m'%x)
            ax.set_xlabel('Map Y [m]'); ax.set_ylabel('Map Z [m]')
    fig.tight_layout();fig.savefig(out/'surface_continuity_cross_sections.png',dpi=145);plt.close(fig)
    guard.checkpoint(time.monotonic()-began)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview-only',action='store_true')
    args=parser.parse_args()
    out=ROOT/'outputs_surface_continuity'; out.mkdir(exist_ok=True)
    baseline=ROOT/'outputs_curved_curb'
    config_path=ROOT/'surface_continuity_constraint.json'
    config=json.loads(config_path.read_text())
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    start=time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from map_surface_grid import build_measured_grid
        from continuous_surface_mesh import TriangleSurfaceIndex
        input_paths=[ROOT/'pcd2/GlobalMap.pcd',baseline/'labels.npz',baseline/'GlobalMap_XYZRGB.pcd',config_path]
        stamps={str(path):(path.stat().st_size,path.stat().st_mtime_ns) for path in input_paths}
        original=read_pcd(input_paths[0]); full=original.view(np.float32).reshape(-1,4)
        with np.load(out/'roi.npz') as cache:
            points=cache['points']; ids=cache['source_indices']; before=cache['labels']; corner=cache['is_corner']
        assert np.array_equal(full[ids].view(np.uint32),points.view(np.uint32))
        print('FIT local measured grid',flush=True)
        triangles,nodes,fit_report=build_measured_grid(points,corner,config,guard)
        print(json.dumps(fit_report),flush=True)
        index=TriangleSurfaceIndex(triangles,bin_size=1.)
        after,reason,z,distance,scope,inside=classify_local(points,before,index,config,guard)
        changed=after!=before
        assert np.array_equal(changed,reason>0)
        assert not np.any(changed & ~scope)
        review=coverage_review(points,before,after,z,inside,distance,config)
        review.update(added_blue=int((reason==1).sum()),removed_blue=int((reason>1).sum()),
                      reason_counts={str(k):int((reason==k).sum()) for k in range(6)},
                      outside_scope_labels_unchanged=True)
        save_json(out/'local_surface_review.json',review)
        save_json(out/'surface_fit_report.json',fit_report)
        with (out/'surface_model.npz').open('wb') as stream:
            np.savez(stream,triangles=triangles,**nodes)
        with (out/'local_surface_labels.npz').open('wb') as stream:
            np.savez(stream,source_index=ids,before=before,after=after,reason=reason,
                     predicted_z=z,boundary_distance=distance,inside=inside,scope=scope)
        print(json.dumps(review),flush=True)
        render_local(out,points,before,after,reason,z,config,guard)
        if args.preview_only:return
        with np.load(baseline/'labels.npz') as archive:
            arrays={name:archive[name] for name in archive.files}
        assert np.array_equal(arrays['label'][ids],before)
        arrays['label'][ids]=after
        why=np.zeros(len(full),np.uint8);why[ids]=reason
        arrays['surface_continuity']=why
        arrays['surface_continuity_names']=np.asarray(['unchanged','measured_local_floor_blue',
            'outside_measured_road','uncertain_curb_margin','above_measured_floor','below_measured_floor_unknown'])
        add_ids=ids[reason==1]; remove_ids=ids[reason>1]
        arrays['confidence'][add_ids]=.8
        arrays['confidence'][remove_ids]=0.
        arrays['geometry_provenance'][add_ids]=len(arrays['provenance_names'])
        arrays['provenance_names']=np.append(arrays['provenance_names'],'measured_continuous_surface_grid')
        arrays['scene_kind'][add_ids]=len(arrays['scene_names'])
        arrays['scene_names']=np.append(arrays['scene_names'],'measured_junction_road')
        for name in ['geometry_provenance','scene_kind']:arrays[name][remove_ids]=0
        with np.load(baseline/'labels.npz') as archive:
            old=archive['label']; prior_curb=archive['curb_correction']>0
        total=0
        for first in range(0,len(full),100000):
            began=time.monotonic();last=first+100000
            difference=arrays['label'][first:last]!=old[first:last]
            assert np.array_equal(difference,why[first:last]>0)
            total+=int(difference.sum());guard.checkpoint(time.monotonic()-began)
        assert np.array_equal(arrays['label'][prior_curb],old[prior_curb])
        prior_curb_count=int(prior_curb.sum())
        from geometry_products import _write_and_verify,write_map_previews
        print('EXPORT changed=%d preserve previous curb=%d'%(total,prior_curb_count),flush=True)
        verification,counts,means,extent=_write_and_verify(out/'GlobalMap_XYZRGB.pcd',original,arrays['label'],arrays['confidence'],guard)
        verification.update(labels_checked=len(full),labels_outside_changed_indices_equal=True,
                            previous_curb_corrections_preserved=prior_curb_count)
        save_json(out/'verification.json',verification)
        with (out/'labels.npz.partial').open('wb') as stream:np.savez(stream,**arrays)
        (out/'labels.npz.partial').replace(out/'labels.npz')
        with (out/'changed_points.npz').open('wb') as stream:
            np.savez(stream,source_index=ids[changed],before=before[changed],after=after[changed],reason=reason[changed])
        preview=write_map_previews(original,arrays['label'],[],out,guard,baseline/'labels.npz')
        assert stamps=={str(path):(path.stat().st_size,path.stat().st_mtime_ns) for path in input_paths}
        usage=resource.getrusage(resource.RUSAGE_SELF)
        report={'status':'completed_local_measured_surface_continuity','config':config,'surface_model':fit_report,
                'quality_review':review,'verification':verification,'map_previews':preview,
                'inputs_and_previous_outputs_unchanged':True,'elapsed_seconds':time.monotonic()-start,
                'peak_rss_gib':usage.ru_maxrss/(1024**2),'cpu_seconds':usage.ru_utime+usage.ru_stime,
                'completed_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
                'limits':['Local reviewed road footprint; not automatic full-map road/sidewalk ground truth.',
                          'No synthetic points or filling empty raw LiDAR space.',
                          'Grid cells without measured floor support are not promoted by a broad polynomial.']}
        save_json(out/'report.json',report)
        print('COMPLETE blue=%d red=%d added=%d removed=%d'%(counts[2],counts[0]+counts[1],len(add_ids),len(remove_ids)),flush=True)


if __name__=='__main__':main()

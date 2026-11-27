#!/usr/bin/env python3
"""Enforce user-confirmed existing green entry sides on inherited labels.

The green road polygon and measured surface stay unchanged. Only the two
confirmed curved entry sides veto blue. The bottom plotting cutoff is open.
"""
from workspace_runtime import activate
ROOT=activate()
import datetime
import hashlib
import json
import logging
import resource
import time
from resource_guard import ResourceGuard


def apply_entry_boundary(points, before, config):
    import numpy as np
    from geometry_pipeline import inside_polygons
    from curved_curb_barrier import project_curved_curb
    polygon=np.asarray(config['road_polygon_xy'],dtype=float)
    scope=inside_polygons(points[:,:2],[config['scope_polygon_xy']])
    inside=inside_polygons(points[:,:2],[polygon])
    result=before.copy(); reason=np.zeros(len(points),np.uint8)
    side=np.zeros(len(points),np.uint8)
    details=[]
    for code,chain in enumerate(config['entry_chains'],1):
        vertices=polygon[np.asarray(chain['polygon_vertex_indices'],dtype=int)]
        projection=project_curved_curb(points[:,:2],vertices)
        eligible=scope & projection['in_range'] & (projection['distance']<=config['max_boundary_distance_m'])
        oldblue=before==2
        outside=eligible & ~inside & (projection['signed_distance']>=0) & oldblue
        margin=(eligible & inside & oldblue &
                (projection['signed_distance']>=-config['curb_inset_m']) &
                (projection['signed_distance']<=0))
        result[outside]=1; reason[outside]=1; side[outside]=code
        result[margin]=0; reason[margin]=2; side[margin]=code
        details.append({'side':chain['name'],'outside_old_blue':int(outside.sum()),
                        'boundary_margin_old_blue':int(margin.sum())})
    return result,reason,side,scope,inside,details


def render_comparison(output,p,before,after,reason,config,guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    began=time.monotonic()
    poly=np.asarray(config['road_polygon_xy'])
    bounds=config['view_bounds']
    visible=((p[:,0]>=bounds[0])&(p[:,0]<=bounds[1])&
             (p[:,1]>=bounds[2])&(p[:,1]<=bounds[3])&(p[:,2]>.5)&(p[:,2]<2.))
    fig,axes=plt.subplots(1,3,figsize=(17,6))
    for ax,lab,title in zip(axes[:2],[before,after],
                            ['Before: inherited blue beyond entry sides','After: same green boundaries enforced']):
        red=visible&(lab!=2);blue=visible&(lab==2)
        ax.scatter(p[red,0],p[red,1],s=1,c='red',alpha=.55,rasterized=True)
        ax.scatter(p[blue,0],p[blue,1],s=1,c='blue',alpha=.65,rasterized=True)
        ax.set_title(title,fontsize=11)
    ax=axes[2]
    ax.scatter(p[visible,0],p[visible,1],s=.5,c='silver',alpha=.45,rasterized=True)
    for value,color,name in [(1,'darkorange','Outside: nonroad red'),(2,'purple','Curb band: unknown red')]:
        selected=visible&(reason==value)
        ax.scatter(p[selected,0],p[selected,1],s=6,c=color,label=name)
    ax.set_title('Changed points only',fontsize=11);ax.legend(fontsize=8,loc='upper right')
    for ax in axes:
        ax.plot(np.r_[poly[:,0],poly[0,0]],np.r_[poly[:,1],poly[0,1]],c='limegreen',lw=1.5)
        xy=np.asarray(config['reported_pose_xy']);angle=np.radians(config['reported_pose_yaw_degrees'])
        ax.scatter([xy[0]],[xy[1]],marker='*',s=80,c='yellow',edgecolors='black',zorder=5)
        ax.arrow(xy[0],xy[1],1.6*np.cos(angle),1.6*np.sin(angle),color='black',width=.05,zorder=4)
        ax.set_xlim(bounds[:2]);ax.set_ylim(bounds[2:]);ax.set_aspect('equal');ax.grid(alpha=.15)
        ax.set_xlabel('Map X [m]');ax.set_ylabel('Map Y [m]')
    fig.tight_layout();fig.savefig(output/'entry_boundary_before_after.png',dpi=170,bbox_inches='tight');plt.close(fig)
    guard.checkpoint(time.monotonic()-began)


def main():
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    started=time.monotonic()
    baseline=ROOT/'outputs_surface_continuity'; output=ROOT/'outputs_entry_boundary'
    output.mkdir(exist_ok=True)
    config_path=ROOT/'entry_boundary_constraint.json'
    config=json.loads(config_path.read_text())
    from refine_surface_continuity import save_json
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        source_paths=[ROOT/'pcd2/GlobalMap.pcd',baseline/'GlobalMap_XYZRGB.pcd',baseline/'labels.npz',
                      ROOT/'surface_continuity_constraint.json',config_path]
        stamps={str(p):(p.stat().st_size,p.stat().st_mtime_ns) for p in source_paths}
        original=read_pcd(source_paths[0]); all_points=original.view(np.float32).reshape(-1,4)
        original_config=json.loads(source_paths[3].read_text())
        assert config['road_polygon_xy']==original_config['road_polygon_xy'],'Green boundary moved'
        with np.load(baseline/'roi.npz') as cache:
            points=cache['points']; ids=cache['source_indices']
        assert np.array_equal(points.view(np.uint32),all_points[ids].view(np.uint32))
        with np.load(baseline/'labels.npz') as archive:
            arrays={name:archive[name] for name in archive.files}
        before=arrays['label'][ids].copy();after=before.copy()
        reason=np.zeros(len(points),np.uint8);side=reason.copy();scope=np.zeros(len(points),bool)
        inside=np.zeros(len(points),bool)
        counts={chain['name']:{'outside_old_blue':0,'boundary_margin_old_blue':0} for chain in config['entry_chains']}
        for first in range(0,len(points),50000):
            began=time.monotonic(); last=first+50000
            (after[first:last],reason[first:last],side[first:last],scope[first:last],
             inside[first:last],details)=apply_entry_boundary(points[first:last],before[first:last],config)
            for item in details:
                for key in ('outside_old_blue','boundary_margin_old_blue'):
                    counts[item['side']][key]+=item[key]
            guard.checkpoint(time.monotonic()-began)
        changed=after!=before
        assert np.array_equal(changed,reason>0)
        assert np.all(before[changed]==2) and np.all(after[changed]!=2)
        assert not np.any(changed&~scope)
        assert np.array_equal(after[~changed],before[~changed])
        old_additions=arrays['surface_continuity'][ids]==1
        assert np.array_equal(after[old_additions],before[old_additions])
        # Open lower edge is only a plotting cutoff, not a physical curb.
        bottom=(points[:,1]<144)&(points[:,1]>=143)&(points[:,0]>-140)&(points[:,0]<-132)&(before==2)
        assert bottom.any() and np.all(after[bottom]==2)
        left_entry=(points[:,0]>-142)&(points[:,0]<-138)&(points[:,1]>=144)&(points[:,1]<=150.5)
        right_entry=(points[:,0]>-133.2)&(points[:,0]<-127)&(points[:,1]>=144)&(points[:,1]<=150)
        assert not np.any((left_entry|right_entry)&scope&~inside&(after==2))
        review={'before_blue_roi':int((before==2).sum()),'after_blue_roi':int((after==2).sum()),
                'old_blue_changed_to_nonroad':int((reason==1).sum()),
                'old_blue_changed_to_unknown_boundary':int((reason==2).sum()),'per_side':counts,
                'all_green_polygon_vertices_unchanged':True,'open_bottom_blue_preserved':int(bottom.sum()),
                'prior_surface_additions_preserved':int(old_additions.sum()),
                'remaining_blue_in_reported_outside_lobes':0,'added_blue':0,
                'changed_xyz_bounds':[points[changed,:3].min(axis=0).tolist(),points[changed,:3].max(axis=0).tolist()]}
        save_json(output/'local_boundary_review.json',review)
        with (output/'local_labels.npz').open('wb') as stream:
            np.savez(stream,source_index=ids,before=before,after=after,reason=reason,side=side)
        print(json.dumps(review),flush=True)
        render_comparison(output,points,before,after,reason,config,guard)
        arrays['label'][ids]=after
        full_reason=np.zeros(len(original),np.uint8); full_reason[ids]=reason
        arrays['entry_boundary_correction']=full_reason
        arrays['entry_boundary_names']=np.asarray(['unchanged','outside_user_confirmed_entry_side','uncertain_entry_curb_band'])
        changed_ids=ids[changed]
        arrays['confidence'][changed_ids]=0.
        arrays['geometry_provenance'][changed_ids]=0;arrays['scene_kind'][changed_ids]=0
        with np.load(baseline/'labels.npz') as archive:
            source_labels=archive['label'];old_curve=archive['curb_correction']>0
        for first in range(0,len(original),100000):
            began=time.monotonic();last=first+100000
            assert np.array_equal(arrays['label'][first:last]!=source_labels[first:last],full_reason[first:last]>0)
            guard.checkpoint(time.monotonic()-began)
        assert np.array_equal(arrays['label'][old_curve],source_labels[old_curve])
        from geometry_products import _write_and_verify,write_map_previews
        verification,totals,means,extent=_write_and_verify(output/'GlobalMap_XYZRGB.pcd',original,arrays['label'],arrays['confidence'],guard)
        verification.update(labels_checked=len(original),unchanged_labels_outside_correction=True,
                            previous_curved_curb_corrections_preserved=int(old_curve.sum()),
                            previous_surface_additions_preserved=int((arrays['surface_continuity']==1).sum()),
                            green_boundary_unchanged=True)
        save_json(output/'verification.json',verification)
        with (output/'labels.npz.partial').open('wb') as stream:np.savez(stream,**arrays)
        (output/'labels.npz.partial').replace(output/'labels.npz')
        with (output/'changed_points.npz').open('wb') as stream:
            np.savez(stream,source_index=changed_ids,before=before[changed],after=after[changed],reason=reason[changed],side=side[changed])
        previews=write_map_previews(original,arrays['label'],[],output,guard,baseline/'labels.npz')
        assert stamps=={str(p):(p.stat().st_size,p.stat().st_mtime_ns) for p in source_paths}
        usage=resource.getrusage(resource.RUSAGE_SELF)
        report={'status':'completed_user_confirmed_entry_boundary_correction','config':config,
                'config_sha256':hashlib.sha256(config_path.read_bytes()).hexdigest(),
                'local_review':review,'verification':verification,'previews':previews,
                'inputs_and_previous_outputs_unchanged':True,
                'elapsed_seconds':time.monotonic()-started,'peak_rss_gib':usage.ru_maxrss/(1024**2),
                'cpu_seconds':usage.ru_utime+usage.ru_stime,
                'completed_utc':datetime.datetime.now(datetime.timezone.utc).isoformat()}
        save_json(output/'report.json',report)
        print('COMPLETE removed_blue=%d remaining_blue=%d'%(changed.sum(),totals[2]),flush=True)


if __name__=='__main__':main()

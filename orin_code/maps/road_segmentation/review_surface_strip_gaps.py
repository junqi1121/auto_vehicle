#!/usr/bin/env python3
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard
with ResourceGuard({'cpu_threads':1,'mem_available_min_gb':16,'self_rss_max_gb':4,'host_cpu_busy_max':.7,'duty_cycle':.5}) as guard:
    guard.wait_if_busy()
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from geometry_pipeline import profile_at
    out=ROOT/'outputs_surface_continuity'
    with np.load(out/'roi.npz') as f:
        p=f['points']; ids=f['source_indices']; lab=f['labels']; bounds=f['bounds']
    records=json.loads((out/'roi_sections.json').read_text())
    n=len(p)
    old_inside=np.zeros(n,dtype=bool); old_floor=np.zeros(n,dtype=bool)
    expanded_floor=np.zeros(n,dtype=bool); closest=np.full(n,np.inf,dtype=np.float32)
    for r in records:
        if not r.get('valid'): continue
        began=time.monotonic()
        c=np.asarray(r['center']); fw=np.asarray(r['forward']); lat=np.asarray(r['lateral'])
        delta=p[:,:2]-c[:2]
        s=delta[:,0]*fw[0]+delta[:,1]*fw[1]
        u=delta[:,0]*lat[0]+delta[:,1]*lat[1]
        inside=(u>=r['road_right']+.1)&(u<=r['road_left']-.1)
        take=inside&(np.abs(s)<=2.5)
        j=np.flatnonzero(take)
        z=profile_at(r,u[j],s[j]); known=np.isfinite(z)
        floor=known&(np.abs(z-p[j,2])<=.08)
        old_inside[j[known&(np.abs(s[j])<=.65)]]=True
        old_floor[j[floor&(np.abs(s[j])<=.65)]]=True
        expanded_floor[j[floor]]=True
        closest[j[floor]]=np.minimum(closest[j[floor]],np.abs(s[j[floor]]))
        guard.checkpoint(time.monotonic()-began)
    # This is diagnostic support from observed nearby profiles, not ground truth.
    gaps=(lab!=2)&expanded_floor&~old_inside
    supported_red=(lab!=2)&expanded_floor&old_inside
    critical=(p[:,0]>-150)&(p[:,0]<-125)&(p[:,1]>145)&(p[:,1]<166)
    report={'interpretation':'A nearby measured transverse profile may support a floor point beyond its old 0.65 m strip. This demonstrates strip truncation and is not a segmentation acceptance mask.',
            'roi_points':n,'current_blue':int((lab==2).sum()),
            'nearby_floor_supported_red_no_old_strip':int(gaps.sum()),
            'nearby_floor_supported_red_inside_old_strip':int(supported_red.sum()),
            'fan_area_supported_red_no_old_strip':int((gaps&critical).sum()),
            'fan_area_supported_red_inside_old_strip':int((supported_red&critical).sum()),
            'current_blue_no_old_strip':int(((lab==2)&~old_inside).sum()),
            'no_strip_gap_abs_longitudinal_quantiles_m':np.percentile(closest[gaps],[0,25,50,75,100]).tolist()}
    (out/'strip_gap_diagnosis.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    began=time.monotonic()
    fig,axes=plt.subplots(1,2,figsize=(15,7))
    for ax in axes:
        sel=np.flatnonzero(expanded_floor|(lab==2))
        ax.scatter(p[sel,0],p[sel,1],s=.2,c='0.7',rasterized=True)
        ax.set_xlim(bounds[:2]);ax.set_ylim(bounds[2:]);ax.set_aspect('equal');ax.grid(alpha=.2)
        ax.set_xlabel('Map X [m]');ax.set_ylabel('Map Y [m]')
    blue=np.flatnonzero(lab==2)
    axes[0].scatter(p[blue,0],p[blue,1],s=.8,c='blue',label='Current blue')
    for mask,color,name in ((gaps,'darkorange','Road-height support but outside all old strips'),(supported_red,'purple','Road-height support within some old strip')):
        j=np.flatnonzero(mask)
        axes[1].scatter(p[j,0],p[j,1],s=.8,c=color,label=name)
    for r in records:
        if not 554<=r['index']<=565: continue
        c=np.asarray(r['center']);l=np.asarray(r['lateral']);a=c[:2]+r['road_right']*l;b=c[:2]+r['road_left']*l
        for ax in axes:ax.plot([a[0],b[0]],[a[1],b[1]],c='green',lw=.7,alpha=.6)
    axes[0].set_title('Existing blue and transverse section axes');axes[1].set_title('Why existing nearby floor points are red')
    for ax in axes:ax.legend(loc='lower left',fontsize=7)
    fig.tight_layout();fig.savefig(out/'strip_gap_diagnosis.png',dpi=140);plt.close(fig)
    guard.checkpoint(time.monotonic()-began)

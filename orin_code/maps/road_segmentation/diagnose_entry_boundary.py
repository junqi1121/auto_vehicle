#!/usr/bin/env python3
"""Read cached local point labels to review confirmed entry boundaries."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard,GuardConfig
import json
import time

with ResourceGuard(GuardConfig(cpu_threads=1)) as guard:
    guard.wait_if_busy()
    import numpy as np
    from curved_curb_barrier import project_curved_curb
    out=ROOT/'outputs_entry_boundary';out.mkdir(exist_ok=True)
    source=ROOT/'outputs_surface_continuity'
    config=json.loads((ROOT/'surface_continuity_constraint.json').read_text())
    polygon=np.asarray(config['road_polygon_xy'])
    with np.load(source/'roi.npz') as data:
        p=data['points']; ids=data['source_indices']
    with np.load(source/'local_surface_labels.npz') as data:
        before=data['before']; after=data['after']; inside=data['inside']; scope=data['scope']; z=data['predicted_z']; dist=data['boundary_distance']; reason=data['reason']
    def summary(mask):
        keep=np.flatnonzero(mask)
        finite=keep[np.isfinite(z[keep])]
        return dict(count=len(keep),old_blue=int((before[keep]==2).sum()),prior_added_blue=int((reason[keep]==1).sum()),
            xyz_min=p[keep,:3].min(axis=0).tolist() if len(keep) else None,
            xyz_max=p[keep,:3].max(axis=0).tolist() if len(keep) else None,
            z_quantiles=np.quantile(p[keep,2],[0,.1,.5,.9,1]).tolist() if len(keep) else None,
            supported_floor_count=len(finite),floor_residual_quantiles=np.quantile(p[finite,2]-z[finite],[0,.1,.5,.9,1]).tolist() if len(finite) else None)
    entry=(p[:,1]>=144)&(p[:,1]<=150.5)&(p[:,0]>=-145)&(p[:,0]<=-125)
    blue=after==2
    residual=np.full(len(p),np.inf)
    finite=np.isfinite(z)
    residual[finite]=p[finite,2]-z[finite]
    report={'polygon_vertices':[(i,v.tolist()) for i,v in enumerate(polygon) if 45<=i<=64],
      'entry_blue_outside':summary(entry&scope&blue&~inside),
      'entry_blue_inside_near_edge':summary(entry&scope&blue&inside&(dist<.2)),
      'entry_blue_inside_supported_high':summary(entry&scope&blue&inside&finite&(residual>.12)),
      'entry_blue_inside_supported_low':summary(entry&scope&blue&inside&finite&(residual<-.12)),
      'entry_blue_inside_supported_floor':summary(entry&scope&blue&inside&finite&(np.abs(residual)<=.065)),
      'open_bottom_blue':summary(blue&(p[:,1]<144)&(p[:,1]>=143)&(p[:,0]>-139)&(p[:,0]<-132.9))}
    for side,vertices in [('right',polygon[49:55][::-1]),('left',polygon[55:61][::-1])]:
        began=time.monotonic()
        selected=np.flatnonzero(blue&entry&scope)
        proj=project_curved_curb(p[selected,:2],vertices)
        beyond=proj['in_range']&(proj['signed_distance']>=0)&(proj['distance']<=3)&~inside[selected]
        edge=proj['in_range']&(proj['signed_distance']<0)&(proj['distance']<.2)&inside[selected]
        mask=np.zeros(len(p),bool);mask[selected[beyond]]=True
        report[side+'_outside_veto']=summary(mask)
        mask[:]=False;mask[selected[edge]]=True
        report[side+'_inside_margin']=summary(mask)
        guard.checkpoint(time.monotonic()-began)
    (out/'independent_diagnosis.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

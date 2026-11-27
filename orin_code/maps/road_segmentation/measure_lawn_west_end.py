#!/usr/bin/env python3
"""Supplement finite western lawn extent without overwriting first evidence."""
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  folder=ROOT/'outputs_lawn_boundary';d=np.load(folder/'roi_extension.npz');p=d['points'][:,:3]
  rows=[]
  for x in np.arange(-40.,-34.99,.5):
   begun=time.monotonic();y=6.2-(x+40)*.06
   road=p[(abs(p[:,0]-x)<.6)&(p[:,1]>1)&(p[:,1]<4)&(~d['is_corner'])&(p[:,2]<-1)]
   zroad=float(np.median(road[:,2]))
   near=(abs(p[:,0]-x)<.35)&(abs(p[:,1]-y)<.25)&d['is_corner']&(p[:,2]>zroad-.05)&(p[:,2]<zroad+.3)
   a=p[near];yy=float(np.median(a[:,1])) if len(a)>2 else y
   rows.append({'xy':[float(x),yy],'corner_points':len(a),'road_z_median':zroad,
                'corner_z_median':float(np.median(a[:,2])) if len(a) else None,
                'interpolated':len(a)<3})
   guard.checkpoint(time.monotonic()-begun)
  b=(d['labels']==2)&(p[:,1]>6.2)
  farther=b&(p[:,0]<-40)
  report={
   'front_trace_west_to_east':rows,
   'recommended_front_vertices':[[-40.,6.2],[-38.,6.05],[-35.,5.9]],
   'west_transition_x_m':-40.,'west_transition_uncertainty_m':1.,
   'finite_lawn_scope_min_x':-40.,
   'extent_note':'The west planted-bed meets a higher building forecourt near X -40; exact short transition is vegetation-occluded. False blue grass begins near X -37.8, more than 2 m east of this transition, so the correction does not depend on an exact western semantic edge.',
   'northern_extent_note':'Local outer horizontal edge is measured near Y14.6-14.8 between X -40 and -32. Existing falseblue lies south of it; do not classify beyond that edge simply because it is north of the road.',
   'suggested_outer_vertices_west_to_east':[[-40.,14.8],[-37.,14.7],[-34.,14.6],[-32.,14.5]],
   'outside_transition_blue_count':int(farther.sum()),
   'outside_transition_blue_y_range':[float(p[farther,1].min()),float(p[farther,1].max())] if farther.any()else[],
   'outside_transition_note':'Few existing blue points farther west are within the curb neighborhood; retain this unreviewed forecourt area rather than extending the lawn mask across it.',
   'extension_points':len(p),'read_only_sources':['pcd2/GlobalMap.pcd','outputs_east_access/labels.npz'],
  }
  (folder/'measured_west_lawn_extension.json').write_text(json.dumps(report,indent=2))
  print(json.dumps({k:v for k,v in report.items()if k!='front_trace_west_to_east'},indent=2),flush=True)

if __name__=='__main__':main()

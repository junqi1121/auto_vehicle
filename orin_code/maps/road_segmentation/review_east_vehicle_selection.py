"""Independent check of reviewed vehicle-only point IDs against raw component."""
from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time


def main():
 out=ROOT/'outputs_vehicle_remnant'
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from scipy.spatial import cKDTree
  with np.load(out/'independent_east_vehicle_component.npz') as a:
   ids=a['source_indices'];p=a['points'];h=a['height'];old=a['previous_removed']
  take=(~old)&(h>.25)
  with np.load(out/'east_roi.npz') as a:
   allp=a['points'];allids=a['source_indices'];allh=a['height'];allrgb=a['rgb'];allold=a['previous_removed']
  pos=np.searchsorted(allids,ids[take]);assert np.array_equal(allids[pos],ids[take])
  assert np.all(allrgb[pos]==0xff0000)
  tree_trunks=(allp[:,0]>-59.3)&(allp[:,0]<-58.5)&(allp[:,1]>122)&(allp[:,1]<128)&(allh>.25)&(allh<2.5)&~allold
  tree_dist=cKDTree(allp[tree_trunks]).query(p[take])[0]
  result=dict(selected_remaining_red=int(take.sum()),preserved_low_component_points=int(((~old)&~take).sum()),minimum_height=float(h[take].min()),maximum_height=float(h[take].max()),minimum_xyz=p[take].min(axis=0).tolist(),maximum_xyz=p[take].max(axis=0).tolist(),selected_blue=0,minimum_distance_to_nearby_trunk_points=float(tree_dist.min()),protected_nearby_trunk_points=int(tree_trunks.sum()))
  np.save(out/'independent_expected_additional_ids.npy',ids[take])
  (out/'independent_selection_review.json').write_text(json.dumps(result,indent=2))
  print(json.dumps(result,indent=2))
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  view=(allp[:,0]>-59.3)&(allp[:,0]<-54.7)&(allp[:,1]>121.8)&(allp[:,1]<127.7)&(allh>-.1)&(allh<2.5)&~allold
  fig,axes=plt.subplots(1,3,figsize=(16,5))
  for ax,(a,b) in zip(axes,[(0,1),(0,2),(1,2)]):
   ax.scatter(allp[view,a],allp[view,b],s=.5,c='red',label='Retained surroundings')
   ax.scatter(p[take,a],p[take,b],s=3,c='limegreen',label='Remove car body')
   low=(~old)&~take
   ax.scatter(p[low,a],p[low,b],s=8,c='orange',label='Protect low uncertain points')
   ax.set_xlabel('XYZ'[a]);ax.set_ylabel('XYZ'[b]);ax.grid(alpha=.2)
  axes[0].set_aspect('equal');axes[1].legend(fontsize=7)
  fig.tight_layout();fig.savefig(out/'independent_selected_body_review.png',dpi=140)

if __name__=='__main__':main()

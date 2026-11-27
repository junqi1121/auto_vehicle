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
  from scipy.sparse import coo_matrix
  from scipy.sparse.csgraph import connected_components
  with np.load(out/'east_roi.npz') as a:
   p=a['points'];ids=a['source_indices'];rgb=a['rgb'];removed=a['previous_removed'];h=a['height'];floor=a['road_z']
  scope=(p[:,0]>=-59)&(p[:,0]<=-54.5)&(p[:,1]>=121.5)&(p[:,1]<=128)&(h>=.20)&(h<=1.85)&(rgb==0xff0000)
  take=np.flatnonzero(scope);q=p[take]
  tree=cKDTree(q)
  reports=[]
  for radius in [.18,.25,.32]:
   began=time.monotonic();pairs=tree.query_pairs(radius,output_type='ndarray')
   graph=coo_matrix((np.ones(len(pairs),dtype=np.uint8),(pairs[:,0],pairs[:,1])),shape=(len(q),len(q)))
   n,lab=connected_components(graph,directed=False)
   stats=[]
   for c in range(n):
    v=take[lab==c]
    if len(v)<10:continue
    stats.append(dict(component=int(c),raw_points=len(v),remaining_points=int((~removed[v]).sum()),min_xyz=p[v].min(axis=0).tolist(),max_xyz=p[v].max(axis=0).tolist(),height_minmax=[float(h[v].min()),float(h[v].max())]))
   stats.sort(key=lambda a:a['raw_points'],reverse=True)
   reports.append(dict(radius_m=radius,components=stats))
   guard.checkpoint(time.monotonic()-began)
   if radius==.25:
    seed=int(tree.query([-57,123.3,.6])[1]);target=lab[seed];v=take[lab==target]
    np.savez(out/'independent_east_vehicle_component.npz',source_indices=ids[v],points=p[v],height=h[v],previous_removed=removed[v],radius_m=radius)
  (out/'independent_east_vehicle_components.json').write_text(json.dumps(reports,indent=2))
  print(json.dumps(reports,indent=2))
if __name__=='__main__':main()

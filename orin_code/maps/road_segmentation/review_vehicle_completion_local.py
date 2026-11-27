from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import json,time

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from vehicle_completion_geometry import curb_x,road_z
  out=ROOT/'outputs_vehicle_completion'
  a=np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz');p=a['points'];ids=a['source_indices'];d=np.load(out/'local_decisions.npz');c=json.loads((ROOT/'vehicle_completion_constraint.json').read_text())
  new=d['remove']&~d['previous_remove'];changed=d['after']!=d['before'];r=p[new]
  dist=r[:,0]-curb_x(r[:,1],c);dz=r[:,2]-road_z(r[:,:2],c)
  rows=[{'source_index':int(i),'xyz':q.tolist(),'roadward_curb_distance':float(dc),'height_above_road':float(dh)} for i,q,dc,dh in zip(ids[new],r,dist,dz)]
  rows.sort(key=lambda a:a['roadward_curb_distance'])
  print(json.dumps(rows,indent=2))
  (out/'independent_new_removals.json').write_text(json.dumps(rows,indent=2))
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  fig,ax=plt.subplots(figsize=(10,8))
  sel=(p[:,1]>121.6)&(p[:,1]<127.8)&(p[:,0]>-58)&(p[:,0]<-54.8)&(p[:,2]<.25)
  ax.scatter(p[sel,0],p[sel,1],s=1,c='gray',alpha=.4)
  ax.scatter(r[:,0],r[:,1],s=18,c='purple',label='Newly removed red')
  ax.scatter(p[changed,0],p[changed,1],s=8,c='blue',label='Recovered measured ground')
  yy=np.linspace(121.6,127.8,100);xx=curb_x(yy,c);ax.plot(xx,yy,c='green',label='Curb model')
  ax.fill_betweenx(yy,xx-.07,xx+.07,color='green',alpha=.2,label='+/-7cm witness uncertainty');ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend();fig.tight_layout();fig.savefig(out/'independent_removal_curb_review.png',dpi=140);plt.close(fig)
if __name__=='__main__':main()

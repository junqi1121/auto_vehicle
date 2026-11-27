#!/usr/bin/env python3
"""Measure finite planted-bed curb traces; retain the actual north crossing."""
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from scipy.spatial import cKDTree
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  folder=ROOT/'outputs_lawn_boundary';d=np.load(folder/'roi.npz');raw=d['points'][:,:3]
  low=(d['residual']>-.3)&(d['residual']<.65)
  p=raw[low&~d['is_corner']];c=raw[low&d['is_corner']]
  st=cKDTree(p[:,:2]);ct=cKDTree(c[:,:2])
  guides={'west_lawn_front':[[-35,5.9],[-30,5.7],[-25,5.45],[-20,5.2],[-16,5.0],[-15.25,5.1]],
          'east_lawn_front':[[-6.5,4.8],[-4,4.65],[0,4.45],[4,4.25],[8,4.05],[10,3.95],[11,3.8],[12,3.35],[13,2.9],[14,2.55],[15,2.3],[16,2.1]],
          'crossing_west_edge':[[-15.25,5.1],[-15.15,8],[-15.0,12],[-14.85,16],[-14.7,20],[-14.6,23]],
          'crossing_east_edge':[[-6.5,4.8],[-6.6,8],[-6.6,12],[-6.6,16],[-6.5,20],[-6.4,23]]}
  result={}
  for name,guide in guides.items():
   rows=[];a=np.array(guide,float);arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
   for s in np.arange(0,arc[-1]+.001,.5):
    started=time.monotonic();q=np.array([np.interp(s,arc,a[:,i])for i in range(2)])
    lo=max(0,s-.3);hi=min(arc[-1],s+.3)
    tangent=np.array([np.interp(hi,arc,a[:,i])-np.interp(lo,arc,a[:,i])for i in range(2)]);tangent/=np.linalg.norm(tangent)
    normal=np.array([-tangent[1],tangent[0]])
    nearby=c[ct.query_ball_point(q,.65)];delta=nearby[:,:2]-q;along=delta.dot(tangent);across=delta.dot(normal)
    good=(abs(along)<.4)&(abs(across)<.3)
    # Real ridge edge shown by CornerMap; do not estimate from semantic colors.
    near=nearby[good];off=across[good]
    shift=float(np.median(off)) if len(near)>=3 else 0.
    pos=q+shift*normal
    if len(near):cz=float(np.quantile(near[:,2],.25))
    else:cz=None
    rows.append({'guide_xy':q.tolist(),'xy':pos.tolist(),'corner_count':int(len(near)),'corner_z25':cz,'interpolated':len(near)<3})
    guard.checkpoint(time.monotonic()-started)
   result[name]=rows
  result['notes']=[
    'Current heading is west, so north is the reported right side.',
    'Two planted beds are separated by a genuine approximately 8.5 m wide northward paved crossing, near X -15 to -6.5. Do not bridge this opening with a grass veto.',
    'The near-road rim is commonly 4-10 cm above pavement, while soil farther behind it is equal to or below pavement. Same-height/flatness tests are not sufficient road evidence.',
    'Measured point positions are evidence candidates within hand-reviewed search guides. They are not a fully automated semantic lawn map.',
    'West/front finite scope X[-35,-15.25]; east/front scope X[-6.5,16]. Interior can be masked only on corresponding planted side, with real crossing excluded.'
  ]
  (folder/'measured_lawn_boundaries.json').write_text(json.dumps(result,indent=2))
  fig,ax=plt.subplots(figsize=(16,8))
  ids=np.flatnonzero(low);colors=np.where(d['labels'][ids]==2,'blue','red')
  ax.scatter(raw[ids,0],raw[ids,1],s=.4,c=colors,alpha=.5)
  for name,rows in result.items():
   if name=='notes':continue
   xy=np.array([r['xy']for r in rows]);ax.plot(xy[:,0],xy[:,1],'.-',color='limegreen',lw=1.5,ms=2,label=name)
  ax.axvspan(-14.4,-7.1,color='gold',alpha=.15,label='retain genuine paved crossing')
  ax.set_xlim(-36,18);ax.set_ylim(-1,23);ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=8)
  ax.set_title('Measured finite lawn-side curb candidates; yellow = preserved crossing core')
  fig.tight_layout();fig.savefig(folder/'measured_lawn_boundaries.png',dpi=150);plt.close(fig)
  print('measured_lawn_boundaries.json',flush=True)

if __name__=='__main__':main()

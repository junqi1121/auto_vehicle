#!/usr/bin/env python3
"""Read-only original-map extraction around the western planted-bed end."""
from workspace_runtime import activate
ROOT=activate()
import json,time
from resource_guard import ResourceGuard

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  from scipy.spatial import cKDTree
  from pcd_io import read_pcd
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  D=ROOT/'outputs_lawn_boundary';original=read_pcd(ROOT/'pcd2/GlobalMap.pcd')
  p=original.view(np.float32).reshape(-1,4)
  nc=len(read_pcd(ROOT/'pcd2/CornerMap.pcd'))
  with np.load(ROOT/'outputs_east_access/labels.npz') as z:labels=z['label']
  chunks=[]
  for first in range(0,len(p),100000):
   started=time.monotonic();a=p[first:first+100000]
   good=(a[:,0]>=-45)&(a[:,0]<-35)&(a[:,1]>=-16)&(a[:,1]<=23)
   chunks.append(np.flatnonzero(good)+first);guard.checkpoint(time.monotonic()-started)
  ids=np.concatenate(chunks);a=p[ids]
  np.savez(D/'roi_extension.npz',points=a,source_indices=ids,labels=labels[ids],is_corner=ids<nc,bounds=np.array([-45.,-35.,-16.,23.]))
  records=json.loads((ROOT/'outputs_trajectory/sections.json').read_text())['records']
  records=[r for r in records if -50<r['center'][0]<-30 and -5<r['center'][1]<5]
  centers=np.array([r['center'][:2]for r in records]);_,near=cKDTree(centers).query(a[:,:2]);delta=a[:,:2]-centers[near]
  forward=np.array([r['forward']for r in records]);lateral=np.array([r['lateral']for r in records]);planes=np.array([r['plane']for r in records])
  pred=np.sum(delta*forward[near],axis=1)*planes[near,0]+np.sum(delta*lateral[near],axis=1)*planes[near,1]+planes[near,2]
  res=a[:,2]-pred;low=(res>-.3)&(res<.65)
  # Include the old end in evidence views, preserving both original archives.
  old=np.load(D/'roi.npz');sel=(old['points'][:,0]<-28)
  full=np.r_[a,old['points'][sel]];lc=np.r_[labels[ids],old['labels'][sel]];co=np.r_[ids<nc,old['is_corner'][sel]];res=np.r_[res,old['residual'][sel]]
  low=(res>-.3)&(res<.65)
  fig,axes=plt.subplots(2,2,figsize=(12,12))
  ii=np.flatnonzero(low);b=ii[lc[ii]==2];r=ii[lc[ii]!=2]
  axes[0,0].scatter(full[r,0],full[r,1],s=.8,c='red');axes[0,0].scatter(full[b,0],full[b,1],s=.8,c='blue')
  im=axes[0,1].scatter(full[ii,0],full[ii,1],s=.9,c=res[ii],vmin=-.1,vmax=.15,cmap='viridis');fig.colorbar(im,ax=axes[0,1])
  ci=ii[co[ii]];axes[1,0].scatter(full[ci,0],full[ci,1],s=3,c=res[ci],vmin=-.1,vmax=.15,cmap='viridis')
  ax=axes[1,1]
  for x,col in zip([-44,-42,-40,-38,-36],['purple','blue','green','orange','red']):
   cut=low&(~co)&(abs(full[:,0]-x)<.3)
   ax.scatter(full[cut,1],full[cut,2],s=2,c=col,label='X %.0f'%x,alpha=.6)
  ax.set_xlim(-2,20);ax.set_ylim(-1.8,-.8);ax.legend();ax.grid(alpha=.2);ax.set_xlabel('Y');ax.set_ylabel('Raw Z')
  for ax in axes.ravel()[:3]:ax.set_xlim(-45,-28);ax.set_ylim(-3,23);ax.set_aspect('equal');ax.grid(alpha=.2)
  axes[0,0].set_title('Baseline labels');axes[0,1].set_title('Height relative to road prior');axes[1,0].set_title('CornerMap low structures');axes[1,1].set_title('Independent raw cuts')
  fig.tight_layout();fig.savefig(D/'west_lawn_extension.png',dpi=140);plt.close(fig)
  print('extension points',len(ids),'blue',int((labels[ids]==2).sum()),flush=True)

if __name__=='__main__':main()

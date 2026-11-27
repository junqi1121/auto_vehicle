#!/usr/bin/env python3
"""Extract and inspect only the campus corridor lawn boundary reported by the user."""
from workspace_runtime import activate
ROOT=activate()
import json
import logging
import time
from resource_guard import ResourceGuard

def main():
    output=ROOT/'outputs_lawn_boundary'
    output.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from scipy.stats import binned_statistic_2d
        from pcd_io import read_pcd
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        original=read_pcd(ROOT/'pcd2'/'GlobalMap.pcd')
        pts=original.view(np.float32).reshape(-1,4)
        nc=len(read_pcd(ROOT/'pcd2'/'CornerMap.pcd'))
        with np.load(ROOT/'outputs_east_access'/'labels.npz') as archive:
            labels=archive['label']
        bounds=np.array([-35.,35.,-16.,23.])
        pieces=[]
        for first in range(0,len(pts),100000):
            began=time.monotonic(); a=pts[first:first+100000]
            keep=(a[:,0]>=bounds[0])&(a[:,0]<=bounds[1])&(a[:,1]>=bounds[2])&(a[:,1]<=bounds[3])
            pieces.append(np.flatnonzero(keep)+first)
            guard.checkpoint(time.monotonic()-began)
        ids=np.concatenate(pieces); p=pts[ids]
        records=json.loads((ROOT/'outputs_trajectory'/'sections.json').read_text())['records']
        records=[r for r in records if bounds[0]-10<r['center'][0]<bounds[1]+10 and bounds[2]-10<r['center'][1]<bounds[3]+10]
        centers=np.asarray([r['center'] for r in records]); forwards=np.asarray([r['forward'] for r in records]); laterals=np.asarray([r['lateral'] for r in records]); planes=np.asarray([r['plane'] for r in records])
        tree=cKDTree(centers[:,:2]); prediction=np.empty(len(p))
        for first in range(0,len(p),50000):
            began=time.monotonic(); a=p[first:first+50000]; _,near=tree.query(a[:,:2])
            delta=a[:,:2]-centers[near,:2]
            along=np.sum(delta*forwards[near],axis=1); across=np.sum(delta*laterals[near],axis=1)
            prediction[first:first+len(a)]=planes[near,2]+along*planes[near,0]+across*planes[near,1]
            guard.checkpoint(time.monotonic()-began)
        residual=p[:,2]-prediction
        floor=(residual>-.35)&(residual<.65)
        np.savez(output/'roi.npz',points=p,source_indices=ids,labels=labels[ids],is_corner=ids<nc,
                 reference_z=prediction,residual=residual,bounds=bounds)
        (output/'roi_sections.json').write_text(json.dumps(records))
        with np.load(ROOT/'outputs_east_access'/'labels.npz') as archive:
            np.savez(output/'roi_provenance.npz',source_indices=ids,provenance=archive['geometry_provenance'][ids],scene_kind=archive['scene_kind'][ids],confidence=archive['confidence'][ids],provenance_names=archive['provenance_names'],scene_names=archive['scene_names'])
        print('ROI points=%d floor_band=%d blue=%d'%(len(p),floor.sum(),(labels[ids]==2).sum()),flush=True)
        began=time.monotonic()
        fig,axes=plt.subplots(2,2,figsize=(14,13))
        visible=np.flatnonzero(floor)
        red=visible[labels[ids[visible]]!=2]; blue=visible[labels[ids[visible]]==2]
        axes[0,0].scatter(p[red,0],p[red,1],s=.4,c='red',alpha=.4)
        axes[0,0].scatter(p[blue,0],p[blue,1],s=.6,c='blue',alpha=.7)
        axes[0,0].set_title('Current labels, measured low surfaces')
        sc=axes[0,1].scatter(p[visible,0],p[visible,1],c=residual[visible],vmin=-.15,vmax=.35,cmap='viridis',s=.6)
        fig.colorbar(sc,ax=axes[0,1],label='Height relative to nearby road plane [m]')
        axes[0,1].set_title('Local height residual (prior only)')
        ci=np.flatnonzero(floor&(ids<nc))
        sc=axes[1,0].scatter(p[ci,0],p[ci,1],c=residual[ci],vmin=-.15,vmax=.35,cmap='viridis',s=2)
        fig.colorbar(sc,ax=axes[1,0],label='Local height residual [m]')
        axes[1,0].set_title('CornerMap low edge points')
        xedges=np.arange(bounds[0],bounds[1]+.2,.2); yedges=np.arange(bounds[2],bounds[3]+.2,.2)
        surf=floor&(ids>=nc)
        med,_,_,_=binned_statistic_2d(p[surf,0],p[surf,1],residual[surf],statistic='median',bins=[xedges,yedges])
        im=axes[1,1].imshow(med.T,origin='lower',extent=bounds,interpolation='none',vmin=-.15,vmax=.35,cmap='viridis')
        fig.colorbar(im,ax=axes[1,1],label='Median local height residual [m]')
        axes[1,1].set_title('SurfMap 0.20 m cells')
        for ax in axes.ravel():
            ax.plot(centers[:,0],centers[:,1],color='black',lw=1)
            for r in records:
                if r['index']%5==0 and bounds[0]<r['center'][0]<bounds[1] and bounds[2]<r['center'][1]<bounds[3]:
                    ax.text(r['center'][0],r['center'][1],str(r['index']),fontsize=6)
            ax.scatter([16.4868507],[-.3842634],s=50,c='yellow',edgecolors='black',marker='*',zorder=5)
            ax.arrow(16.4868507,-.3842634,-2.487161226,0.253039598,width=.10,color='black',zorder=5)
            ax.set_xlim(bounds[:2]);ax.set_ylim(bounds[2:]);ax.set_aspect('equal');ax.grid(alpha=.2)
            ax.set_xlabel('Map X [m]');ax.set_ylabel('Map Y [m]')
        fig.tight_layout(); fig.savefig(output/'roi_inspection.png',dpi=160);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)

if __name__=='__main__': main()

#!/usr/bin/env python3
"""Measure north-junction curbs from raw ROI XYZ, independent of route strips."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from scipy.stats import binned_statistic_2d
        out = ROOT/'outputs_surface_continuity'
        d = np.load(out/'roi.npz')
        p, corner, labels = d['points'], d['is_corner'], d['labels']
        low = (p[:, 2] > .4) & (p[:, 2] < 2.)
        blue = (labels == 2) & (p[:, 1] > 148)
        # Plane removes only broad east-west grade for viewing curb-height jumps.
        sample = p[blue, :3][::4]
        design = np.c_[sample[:, 0]+135, sample[:, 1]-156, np.ones(len(sample))]
        keep = np.ones(len(sample), bool)
        for _ in range(4):
            plane = np.linalg.lstsq(design[keep], sample[keep, 2], rcond=None)[0]
            residual = sample[:, 2]-design@plane
            keep = np.abs(residual) < .07
        reference = (p[:, 0]+135)*plane[0] + (p[:, 1]-156)*plane[1]+plane[2]
        relative = p[:, 2]-reference
        print('Independent broad road plane', plane, 'fit inliers', keep.sum(), '/', len(keep), flush=True)
        started=time.monotonic()
        fig, axes=plt.subplots(1, 2, figsize=(14, 9))
        for ax, mask, title in [(axes[0],low&~corner,'SurfMap measured elevations'),
                                (axes[1],low&corner,'CornerMap low edges')]:
            ix=np.flatnonzero(mask)
            if len(ix)>100000: ix=ix[::2]
            sc=ax.scatter(p[ix,0],p[ix,1],c=relative[ix],s=.4 if ax is axes[0] else 2,
                          vmin=-.15,vmax=.30,cmap='viridis')
            ax.set_title(title+' (independent broad plane removed)')
            ax.set_xlim(-160,-110);ax.set_ylim(139,174);ax.set_aspect('equal');ax.grid(alpha=.2)
        fig.colorbar(sc,ax=axes.ravel().tolist(),shrink=.6,label='Height above broad road plane [m]')
        fig.savefig(out/'independent_road_elevation.png',dpi=150);plt.close(fig)
        guard.checkpoint(time.monotonic()-started)
        xs=[-157.,-151.,-145.,-139.,-133.,-127.,-121.,-115.]
        fig,axes=plt.subplots(4,2,figsize=(14,13))
        profiles=[]
        for x,ax in zip(xs,axes.ravel()):
            began=time.monotonic()
            mask=(np.abs(p[:,0]-x)<.50)&low&(p[:,1]>143)&(p[:,1]<174)
            ax.scatter(p[mask&~corner,1],p[mask&~corner,2],s=.5,c='gray')
            ax.scatter(p[mask&corner,1],p[mask&corner,2],s=3,c='orange')
            vals=[]
            for y in np.arange(143.1,173.9,.2):
                m=mask&~corner&(np.abs(p[:,1]-y)<.1)
                z=p[m,2]
                if len(z)<4: vals.append([float(y),None,0]);continue
                zs=np.sort(z)
                # Densest 10-cm vertical band suppresses isolated leaves/outliers.
                count=np.searchsorted(zs,zs+.10,side='right')-np.arange(len(zs))
                i=int(np.argmax(count));band=zs[i:i+count[i]]
                vals.append([float(y),float(np.median(band)),len(band)])
            a=np.array([[v[0],v[1] if v[1] is not None else np.nan] for v in vals])
            ax.plot(a[:,0],a[:,1],c='black',lw=.8)
            ax.set_title('X = %.1f ± 0.5 m: raw north-south cut'%x)
            ax.set_xlim(143,174);ax.set_ylim(.6,1.9);ax.grid(alpha=.2)
            ax.set_xlabel('Map Y [m]');ax.set_ylabel('Map Z [m]')
            profiles.append({'x':x,'samples_y_z_count':vals})
            guard.checkpoint(time.monotonic()-began)
        fig.tight_layout();fig.savefig(out/'raw_junction_curb_profiles.png',dpi=150);plt.close(fig)
        (out/'raw_junction_curb_profiles.json').write_text(json.dumps({'independent_plane':plane.tolist(),'profiles':profiles},indent=2))


if __name__=='__main__': main()

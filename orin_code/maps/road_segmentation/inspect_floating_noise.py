#!/usr/bin/env python3
"""Bounded diagnosis of the north wide road and airborne points beyond it."""
from workspace_runtime import activate
ROOT = activate()
import json
import logging
import time
from resource_guard import ResourceGuard


def main():
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    out = ROOT / 'outputs_floating_noise'
    out.mkdir(exist_ok=True)
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd, xyz_array
        source = read_pcd(ROOT/'outputs_parked_road/full/GlobalMap_XYZRGB.pcd')
        removed = np.load(ROOT/'outputs_parked_road/removal_mask.npy', mmap_mode='r')
        chunks, ids, rgb = [], [], []
        for first in range(0, len(source), 100000):
            began = time.monotonic()
            q = xyz_array(source[first:first+100000])
            good = ((q[:,0] > -180) & (q[:,0] < 20) & (q[:,1] > 125) &
                    (q[:,1] < 285) & ~removed[first:first+len(q)])
            chunks.append(q[good]); ids.append(np.flatnonzero(good)+first)
            rgb.append(source['rgb'][first:first+len(q)].view('<u4')[good])
            guard.checkpoint(time.monotonic()-began)
        p = np.concatenate(chunks); ids = np.concatenate(ids); rgb = np.concatenate(rgb)
        np.savez(out/'roi.npz', points=p, source_indices=ids, rgb=rgb)
        blue = rgb == 255
        design = np.column_stack((p[blue,0],p[blue,1],np.ones(blue.sum())))
        coeff = np.linalg.lstsq(design,p[blue,2],rcond=None)[0]
        residual = p[:,2] - (p[:,:2].dot(coeff[:2])+coeff[2])
        report = dict(points=len(p), blue=int(blue.sum()), bounds=[p.min(axis=0).tolist(),p.max(axis=0).tolist()],
                      diagnostic_ground_plane=coeff.tolist(),
                      z_quantiles=np.quantile(p[:,2],[0,.01,.1,.5,.9,.99,1]).tolist(),
                      ground_residual_quantiles=np.quantile(residual[blue],[0,.01,.5,.99,1]).tolist())
        (out/'roi_report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report),flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        # Deterministic thinning for review, actual deletion never uses a sample.
        sample=np.arange(0,len(p),max(1,len(p)//350000))
        colors=np.where(blue[sample],'blue','red')
        fig,axes=plt.subplots(1,2,figsize=(15,9))
        axes[0].scatter(p[sample,0],p[sample,1],c=colors,s=.2)
        axes[0].set_xlabel('Map X');axes[0].set_ylabel('Map Y');axes[0].set_aspect('equal')
        sc=axes[1].scatter(p[sample,0],p[sample,1],c=residual[sample],s=.2,cmap='viridis',vmin=0,vmax=20)
        axes[1].set_xlabel('Map X');axes[1].set_ylabel('Map Y');axes[1].set_aspect('equal');fig.colorbar(sc,ax=axes[1],label='Height above diagnostic road plane [m]')
        fig.tight_layout();fig.savefig(out/'north_overview.png',dpi=140);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        fig,axes=plt.subplots(3,1,figsize=(14,10))
        for ax,(lo,hi) in zip(axes,[(-160,-120),(-120,-80),(-80,-30)]):
            take=sample[(p[sample,0]>=lo)&(p[sample,0]<hi)]
            ax.scatter(p[take,1],residual[take],c=np.where(blue[take],'blue','red'),s=.4)
            ax.set_title('Map X=%d..%d'%(lo,hi));ax.set_xlim(125,280);ax.set_ylim(-5,45)
            ax.set_xlabel('Map Y');ax.set_ylabel('Height above road [m]');ax.grid(alpha=.2)
        fig.tight_layout();fig.savefig(out/'north_side_views.png',dpi=140);plt.close(fig)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Independent exported-PCD audit and actual-boundary grid illustrations."""
from workspace_runtime import activate
ROOT = activate()
import hashlib
import json
import time
from resource_guard import ResourceGuard


def main():
    out = ROOT/'outputs_road_boundary'
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd, xyz_array
        from road_boundary_grid import BoundaryIndex, GridGeometry, overlay_cells
        doc = json.loads((out/'boundary_segments.json').read_text())
        segments = doc['segments']
        assert doc['frame_id'] == 'map'
        enabled = [s for s in segments if s['planner_enabled']]
        assert all(s['status'] in ('confirmed','inferred') for s in enabled)
        xyz = np.concatenate([np.asarray(s['xyz'],np.float32) for s in enabled])
        pcd = read_pcd(out/'Road_Boundary.pcd')
        assert pcd.dtype.names == ('x','y','z','rgb')
        assert np.array_equal(xyz.view('<u4'), xyz_array(pcd).view('<u4'))
        rgb = np.concatenate([np.full(len(s['xyz']),
                              0x00ff00 if s['status']=='confirmed' else 0xffa500,np.uint32)
                              for s in enabled])
        assert np.array_equal(pcd['rgb'].view('<u4'),rgb)
        review = read_pcd(out/'Boundary_Review.pcd')
        with np.load(out/'boundary_point_provenance.npz') as a:
            assert np.array_equal(review[a['planner_enabled']].view('<u4'),pcd.view('<u4'))
            assert np.all(a['source_index']==-1)
        for name,stamp in doc['metadata']['source_stamps'].items():
            path=ROOT/name
            assert path.stat().st_size==stamp['bytes'] and path.stat().st_mtime_ns==stamp['mtime_ns']
        index = BoundaryIndex(doc)
        original = read_pcd(ROOT/'outputs_vehicle_completion/full/GlobalMap_XYZRGB.pcd')
        parts=[]
        for first in range(0,len(original),200000):
            began=time.monotonic(); part=original[first:first+200000]
            parts.append(xyz_array(part[part['rgb'].view('<u4')==255]))
            guard.checkpoint(time.monotonic()-began)
        road=np.concatenate(parts)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.colors import ListedColormap
        from matplotlib.lines import Line2D
        views=[('Curved junction',(-147.,-125.),120.),
               ('North entrance',(-137.,145.),84.8),
               ('Low lawn kerb',(16.,-.4),174.2),
               ('Repaired vehicle occlusion',(-56.,124.),90.)]
        fig,axes=plt.subplots(2,2,figsize=(13,12))
        frame_results=[]
        for ax,(name,center,degrees) in zip(axes.flat,views):
            began=time.monotonic(); yaw=np.deg2rad(degrees); c,s=np.cos(yaw),np.sin(yaw)
            origin=(float(center[0]-3.2*c+15.2*s),float(center[1]-3.2*s-15.2*c),0.)
            grid=GridGeometry(167,152,.2,origin,(0.,0.,float(np.sin(yaw/2)),float(np.cos(yaw/2))),'map')
            source=[-1]*(167*152)
            fused,stats=overlay_cells(index,grid,source)
            assert all(a==b or b==100 for a,b in zip(source,fused))
            assert source==[-1]*(167*152)
            xmin,ymin,xmax,ymax=grid.bounds(0)
            near=road[(road[:,0]>=xmin)&(road[:,0]<=xmax)&(road[:,1]>=ymin)&(road[:,1]<=ymax)]
            ax.scatter(near[:,0],near[:,1],s=.7,c='#7fa8f8',alpha=.6,rasterized=True)
            gx,gy=np.meshgrid(np.arange(168)*.2,np.arange(153)*.2)
            mx=origin[0]+c*gx-s*gy; my=origin[1]+s*gx+c*gy
            mask=np.ma.masked_where(np.asarray(fused).reshape(152,167)!=100,
                                    np.ones((152,167)))
            ax.pcolormesh(mx,my,mask,cmap=ListedColormap(['#dc3030']),alpha=.72,shading='flat',rasterized=True)
            for segment in enabled:
                p=np.asarray(segment['xyz'])
                if p[:,0].max()<xmin or p[:,0].min()>xmax or p[:,1].max()<ymin or p[:,1].min()>ymax: continue
                ax.plot(p[:,0],p[:,1],color='#189b44' if segment['status']=='confirmed' else '#f3a326',lw=.8)
            ax.plot([mx[0,0],mx[0,-1],mx[-1,-1],mx[-1,0],mx[0,0]],
                    [my[0,0],my[0,-1],my[-1,-1],my[-1,0],my[0,0]],c='#777777',lw=.7,ls=':')
            ax.scatter([center[0]],[center[1]],marker='*',s=65,c='black',zorder=10)
            ax.arrow(center[0],center[1],2*c,2*s,width=.07,color='black',length_includes_head=True,zorder=10)
            ax.set_xlim(xmin,xmax);ax.set_ylim(ymin,ymax);ax.set_aspect('equal')
            ax.set_title('%s: %d boundary cells'%(name,stats['boundary_cells']))
            ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)');ax.grid(alpha=.15)
            frame_results.append(dict(name=name,example_pose_xy=center,yaw_degrees=degrees,**stats))
            guard.checkpoint(time.monotonic()-began)
        fig.suptitle('Offline preview: extracted kerbs rasterized into the existing 20 cm grid\n'
                     'Illustrative poses; unknown input grid. This is not a live planner capture.',fontsize=12)
        legend=[Line2D([0],[0],color='#7fa8f8',lw=3,label='Measured road'),
                Line2D([0],[0],color='#dc3030',lw=5,label='Added occupied cells'),
                Line2D([0],[0],color='#189b44',lw=2,label='Supported boundary'),
                Line2D([0],[0],color='#f3a326',lw=2,label='Reviewed inferred boundary')]
        fig.legend(handles=legend,loc='lower center',ncol=4)
        began=time.monotonic();fig.tight_layout(rect=[0,.045,1,.95])
        fig.savefig(out/'boundary_grid_preview.png',dpi=160);plt.close(fig)
        guard.checkpoint(time.monotonic()-began)
        report=dict(passed=True,boundary_pcd_points=len(pcd),enabled_segments=len(enabled),
                    boundary_xyzrgb_exact_json_match=True,review_provenance_alignment=True,
                    input_source_stamps_unchanged=True,original_map_unchanged=True,
                    illustrative_grid_frames=frame_results,
                    boundary_json_sha256=hashlib.sha256((out/'boundary_segments.json').read_bytes()).hexdigest(),
                    limitation='Rasterization audit and illustrative poses; no live vehicle test performed.')
        (out/'independent_products_audit.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report),flush=True)


if __name__=='__main__':
    main()

#!/usr/bin/env python3
"""Offline static-geometry registration; writes only in the map workspace."""
from workspace_runtime import activate
ROOT = activate()
import argparse
import json
import time
from pathlib import Path
from resource_guard import ResourceGuard

OUT = ROOT / 'outputs_boundary_surfmap'
SOURCE = ROOT / 'outputs_vehicle_completion/GlobalMap_XYZRGB_clean.pcd'
TARGET = Path('/home/paper/maps/SurfMap_filtered4.pcd')
BOUNDARY = ROOT / 'outputs_traversable_area/Road_Boundary.pcd'


def checkpoint(guard, began):
    guard.checkpoint(time.monotonic() - began)


def voxel(x, size):
    import numpy as np
    grid = np.floor(x / size).astype(np.int64)
    _, inv, count = np.unique(grid, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(inv, weights=x[:, j]) / count for j in range(3)])


def local_geometry(x, guard, k=32, radius=1.6):
    import numpy as np
    from scipy.spatial import cKDTree
    tree = cKDTree(x)
    normals = np.zeros_like(x)
    values = np.zeros_like(x)
    good = np.zeros(len(x), bool)
    for first in range(0, len(x), 6000):
        began = time.monotonic()
        d, idx = tree.query(x[first:first+6000], k=k)
        q = x[idx]
        delta = q-q.mean(axis=1)[:, None, :]
        cov = np.einsum('nki,nkj->nij', delta, delta)/k
        e, v = np.linalg.eigh(cov)
        normals[first:first+len(q)] = v[:, :, 0]
        values[first:first+len(q)] = e
        good[first:first+len(q)] = (d[:, -1]<radius) & (e[:, 1]>.025)
        checkpoint(guard, began)
    planarity = (values[:, 1]-values[:, 0])/np.maximum(values[:, 2], 1e-12)
    curvature = values[:, 0]/np.maximum(values.sum(axis=1), 1e-12)
    planar = good & (curvature<.018) & (planarity>.45)
    wall = planar & (np.abs(normals[:, 2])<.22)
    return normals, values, planar, wall


def prepare(guard):
    import numpy as np
    from pcd_io import read_pcd, xyz_array
    from downsample_segmented_map import digest
    OUT.mkdir(exist_ok=True)
    stats={}
    for name, path in [('source', SOURCE), ('target', TARGET)]:
        began=time.monotonic()
        a=read_pcd(path)
        # Uniform stride reduces raw source density before voxel aggregation.
        # Pure-blue road is explicitly excluded from static source registration.
        if name=='source':
            a=a[::3]
            a=a[(a['rgb'].view('<u4') & 0xffffff)!=255]
        xyz=xyz_array(a).astype(np.float64)
        xyz=xyz[np.isfinite(xyz).all(axis=1)]
        xyz=voxel(xyz, .35)
        checkpoint(guard,began)
        print(name,'voxel points',len(xyz),flush=True)
        normals,eigen,planar,wall=local_geometry(xyz,guard)
        np.savez(OUT/(name+'_geometry.npz'),xyz=xyz,normals=normals,
                 eigen=eigen,planar=planar,wall=wall)
        stats[name]={'path':str(path),'sha256':digest(path,guard),
                     'voxel_points':len(xyz),'planar_points':int(planar.sum()),
                     'wall_points':int(wall.sum()),'range':[xyz.min(0).tolist(),xyz.max(0).tolist()]}
        print(name, stats[name],flush=True)
    stats['boundary']={'path':str(BOUNDARY),'sha256':digest(BOUNDARY,guard)}
    (OUT/'inputs.json').write_text(json.dumps(stats,indent=2)+'\n')


def load_geometry(name):
    import numpy as np
    with np.load(OUT/(name+'_geometry.npz')) as a:
        return {k:a[k] for k in a.files}


def extended_walls(data):
    """Reject isolated small planar fragments; retain extended wall supports."""
    import numpy as np
    from scipy.ndimage import label
    ids=np.flatnonzero(data['wall']);x=data['xyz'][ids];n=data['normals'][ids]
    angle=np.mod(np.arctan2(n[:,1],n[:,0]),np.pi)
    # Overlapping angular groups avoid splitting a wall at a histogram edge.
    grid=np.floor(x[:,:2]/.8).astype(int)
    low=grid.min(0);ij=grid-low;shape=tuple(ij.max(0)+1)
    accepted=np.zeros(len(x),bool)
    for center in np.arange(0,np.pi,np.pi/12):
        delta=np.abs((angle-center+np.pi/2)%np.pi-np.pi/2)
        subset=np.flatnonzero(delta<np.deg2rad(15))
        mask=np.zeros(shape,bool);mask[tuple(ij[subset].T)]=True
        lab,count=label(mask,structure=np.ones((3,3)))
        labels=lab[tuple(ij[subset].T)]
        cell_count=np.bincount(lab.ravel())
        for component in np.flatnonzero(cell_count>=12):
            if component==0:continue
            member=subset[labels==component]
            if len(member)<20:continue
            if np.linalg.norm(np.ptp(x[member,:2],axis=0))>=6 and np.ptp(x[member,2])>=.7:
                accepted[member]=True
    result=np.zeros(len(data['xyz']),bool);result[ids[accepted]]=True
    return result


def yaw_rotation(degrees):
    import numpy as np
    a=np.deg2rad(degrees)
    return np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1.]])


def coarse(guard):
    import numpy as np
    from scipy.signal import fftconvolve
    from scipy.ndimage import gaussian_filter
    from scipy.spatial import cKDTree
    source=load_geometry('source');target=load_geometry('target')
    sm=extended_walls(source);tm=extended_walls(target)
    np.save(OUT/'source_extended_walls.npy',sm);np.save(OUT/'target_extended_walls.npy',tm)
    s=source['xyz'][sm];t=target['xyz'][tm]
    print('extended wall points',len(s),len(t),flush=True)
    # XY wall occupancy eliminates dependence on clipped target Z and density.
    leaf=1.
    low=np.array([-450.,-450.]);shape=(900,900)
    def occupancy(x):
        grid=np.floor((x[:,:2]-low)/leaf).astype(int)
        keep=((grid>=0)&(grid<np.array(shape))).all(1)
        a=np.zeros(shape,np.float32)
        a[grid[keep,0],grid[keep,1]]=1
        return gaussian_filter(a,.65)
    fixed=occupancy(t)
    rows=[]
    for yaw in np.arange(-180,180,3.):
        began=time.monotonic()
        r=yaw_rotation(yaw);a=occupancy(s@r.T)
        corr=fftconvolve(fixed,a[::-1,::-1],mode='same')
        ij=np.unravel_index(np.argmax(corr),corr.shape)
        shift=(np.array(ij)-np.array(shape)//2)*leaf
        rows.append({'yaw_deg':float(yaw),'translation_xy_m':shift.tolist(),'score':float(corr[ij])})
        checkpoint(guard,began)
    rows.sort(key=lambda r:r['score'],reverse=True)
    (OUT/'coarse_candidates.json').write_text(json.dumps(rows,indent=2)+'\n')
    print('coarse top',json.dumps(rows[:8]),flush=True)


def transform(x,T):
    return x@T[:3,:3].T+T[:3,3]


def refine_xy(s,sn,t,tn,T,guard,threshold=2.,iterations=35):
    import numpy as np
    from scipy.spatial import cKDTree
    tree=cKDTree(t[:,:2])
    for it in range(iterations):
        began=time.monotonic()
        x=transform(s,T);ns=sn@T[:3,:3].T
        d,idx=tree.query(x[:,:2])
        good=(d<threshold)&(np.abs(np.einsum('ij,ij->i',ns,tn[idx]))>.94)
        q=x[good,:2];normal=tn[idx[good],:2];v=t[idx[good],:2]
        residual=np.einsum('ij,ij->i',q-v,normal)
        weight=np.minimum(1,.2/np.maximum(np.abs(residual),1e-9))
        A=np.column_stack((-normal[:,0]*q[:,1]+normal[:,1]*q[:,0],normal))
        update=np.linalg.lstsq(A*np.sqrt(weight[:,None]),-residual*np.sqrt(weight),rcond=None)[0]
        step=np.eye(4);step[:3,:3]=yaw_rotation(np.rad2deg(update[0]));step[:2,3]=update[1:]
        T=step@T
        checkpoint(guard,began)
        if np.linalg.norm(update)<1e-5:break
    return T,{'matches':int(good.sum()),'median_m':float(np.median(np.abs(residual))),
              'p90_m':float(np.percentile(np.abs(residual),90))}


def refine(guard):
    import numpy as np
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    source=load_geometry('source');target=load_geometry('target')
    sm=source['wall'];tm=target['wall']
    s=source['xyz'][sm];sn=source['normals'][sm]
    t=target['xyz'][tm];tn=target['normals'][tm]
    # Give each XY cell one vote so visible wall height does not dominate yaw.
    _,si=np.unique(np.floor(s[:,:2]/.6).astype(int),axis=0,return_index=True)
    _,ti=np.unique(np.floor(t[:,:2]/.6).astype(int),axis=0,return_index=True)
    rows=json.loads((OUT/'coarse_candidates.json').read_text())
    candidates=[]
    for row in rows[:5]:
        T=np.eye(4);T[:3,:3]=yaw_rotation(row['yaw_deg']);T[:2,3]=row['translation_xy_m']
        T,stats=refine_xy(s[si],sn[si],t[ti],tn[ti],T,guard,threshold=4.)
        T,stats=refine_xy(s[si],sn[si],t[ti],tn[ti],T,guard,threshold=1.2)
        candidates.append((T,stats))
        print('XY refined',T.tolist(),stats,flush=True)
    T,stats=min(candidates,key=lambda a:a[1]['median_m']+a[1]['p90_m']-.00002*a[1]['matches'])
    (OUT/'xy_candidates.json').write_text(json.dumps([dict(transform=a.tolist(),stats=b) for a,b in candidates],indent=2)+'\n')
    # Estimate the remaining rotation from compatible local wall normals.
    # Extended wall supports were used for the global initialization only.
    tree=cKDTree(t[:,:2])
    for _ in range(3):
        began=time.monotonic();x=transform(s,T);ns=sn@T[:3,:3].T
        d,idx=tree.query(x[:,:2])
        dot=np.einsum('ij,ij->i',ns,tn[idx])
        good=(d<.65)&(np.abs(dot)>.99)
        a=ns[good];b=tn[idx[good]]*np.sign(dot[good,None])
        u,_,vt=np.linalg.svd(b.T@a)
        correction=np.diag([1.,1.,np.linalg.det(u@vt)])
        r=u@correction@vt
        # Normals estimate is only an initialization; full geometry follows.
        T[:3,:3]=r@T[:3,:3]
        checkpoint(guard,began)
    sh=source['planar']&(np.abs(source['normals'][:,2])>.94)
    th=target['planar']&(np.abs(target['normals'][:,2])>.94)
    sx=transform(source['xyz'][sh],T);tx=target['xyz'][th]
    distance,idx=cKDTree(tx[:,:2]).query(sx[:,:2])
    dz=tx[idx[distance<.8],2]-sx[distance<.8,2]
    bins=np.arange(-10,10.0001,.1);hist,_=np.histogram(dz,bins)
    peak=(bins[np.argmax(hist)]+bins[np.argmax(hist)+1])/2
    selected=dz[np.abs(dz-peak)<.5]
    T[2,3]=np.median(selected)
    print('height seed',T[2,3],'horizontal matches',len(dz),'peak support',len(selected),flush=True)
    np.save(OUT/'initial_transform.npy',T)
    np.savetxt(OUT/'initial_transform.txt',T,fmt='%.12f')
    (OUT/'initial_height.json').write_text(json.dumps({'horizontal_matches':len(dz),'peak_support':len(selected),'dz_percentiles':np.percentile(dz,[1,10,25,50,75,90,99]).tolist()},indent=2)+'\n')


def holdout_mask(x):
    import numpy as np
    tile=np.floor(x[:,:2]/25.).astype(int)
    return ((tile[:,0]+2*tile[:,1])%5)==0


def plane_icp(source,target,T,guard,max_distance=1.,iterations=60,exclude_holdout=True):
    import numpy as np
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    mask=source['planar'].copy()
    if exclude_holdout:mask &= ~holdout_mask(source['xyz'])
    s=source['xyz'][mask];sn=source['normals'][mask]
    t=target['xyz'][target['planar']];tn=target['normals'][target['planar']]
    tree=cKDTree(t);history=[]
    for it in range(iterations):
        began=time.monotonic();x=transform(s,T);ns=sn@T[:3,:3].T
        d,idx=tree.query(x)
        good=(d<max_distance)&(np.abs(np.einsum('ij,ij->i',ns,tn[idx]))>.97)
        p=x[good];q=t[idx[good]];n=tn[idx[good]]
        error=np.einsum('ij,ij->i',p-q,n)
        weight=np.minimum(1.,.08/np.maximum(np.abs(error),1e-9))
        horizontal=np.abs(n[:,2])>.7
        if len(p)<500 or horizontal.sum()<100 or (~horizontal).sum()<50:
            raise ValueError('Insufficient mixed-orientation static surface correspondences')
        # Balance wall and horizontal surface evidence, independent of density.
        if horizontal.sum() and (~horizontal).sum():
            weight[horizontal]*=min(1.,2.*(~horizontal).sum()/horizontal.sum())
        A=np.column_stack((np.cross(p,n),n))
        normalized=A/np.maximum(np.linalg.norm(A,axis=0),1e-12)
        if np.linalg.matrix_rank(normalized)<6:
            raise ValueError('Degenerate six-degree-of-freedom registration geometry')
        update=np.linalg.lstsq(A*np.sqrt(weight[:,None]),-error*np.sqrt(weight),rcond=None)[0]
        step=np.eye(4);step[:3,:3]=Rotation.from_rotvec(update[:3]).as_dcm();step[:3,3]=update[3:]
        T=step@T
        history.append({'iteration':it,'matches':len(p),'wall_matches':int((~horizontal).sum()),
                        'horizontal_matches':int(horizontal.sum()),'median_m':float(np.median(np.abs(error))),
                        'p90_m':float(np.percentile(np.abs(error),90)),
                        'update_rotation_deg':float(np.rad2deg(np.linalg.norm(update[:3]))),
                        'update_translation_m':float(np.linalg.norm(update[3:]))})
        checkpoint(guard,began)
        if np.linalg.norm(update)<2e-6:break
    singular=np.linalg.svd(A*np.sqrt(weight[:,None]),compute_uv=False)
    return T,history,singular


def residuals(source,target,T):
    import numpy as np
    from scipy.spatial import cKDTree
    result={}
    def summary(e,d):
        return {'points':len(e),'plane_abs_median_m':float(np.median(np.abs(e))) if len(e) else None,
                'plane_abs_p90_m':float(np.percentile(np.abs(e),90)) if len(e) else None,
                'nearest_median_m':float(np.median(d)) if len(d) else None,
                'nearest_p90_m':float(np.percentile(d,90)) if len(d) else None}
    for kind in ['wall','planar']:
        s=source['xyz'][source[kind]];sn=source['normals'][source[kind]]
        t=target['xyz'][target[kind]];tn=target['normals'][target[kind]]
        x=transform(s,T);ns=sn@T[:3,:3].T
        d,idx=cKDTree(t).query(x)
        good=(d<1.)&(np.abs(np.einsum('ij,ij->i',ns,tn[idx]))>.97)
        error=np.einsum('ij,ij->i',x-t[idx],tn[idx])
        hold=holdout_mask(s)
        result[kind]={'matched':summary(error[good],d[good]),
                      'holdout':summary(error[good&hold],d[good&hold]),'source_points':len(s)}
        # Target-to-source overlap is more meaningful for height-clipped target.
        dr,ir=cKDTree(x).query(t)
        compat=np.abs(np.einsum('ij,ij->i',tn,ns[ir]))>.97
        reverse=(dr<1.)&compat
        er=np.einsum('ij,ij->i',t-x[ir],ns[ir])
        result[kind]['reverse']=summary(er[reverse],dr[reverse])
        result[kind]['target_points']=len(t)
        result[kind]['target_overlap_1m']=float(reverse.mean())
        tiles=np.floor(s[:,:2]/50).astype(int)
        regional=[]
        for tile in np.unique(tiles[good],axis=0):
            mask=good&(tiles==tile).all(1)
            if mask.sum()<20:continue
            regional.append(dict(source_tile_xy_m=(tile*50).tolist(),**summary(error[mask],d[mask])))
        result[kind]['regions']=regional
    return result


def optimize(guard):
    import numpy as np
    from scipy.spatial.transform import Rotation
    source=load_geometry('source');target=load_geometry('target')
    initial=np.load(OUT/'initial_transform.npy')
    trials=[]
    for dz in [0.,-.6,.6]:
        T=initial.copy();T[2,3]+=dz
        T,history,singular=plane_icp(source,target,T,guard,max_distance=1.5,iterations=45)
        T,history2,singular=plane_icp(source,target,T,guard,max_distance=.7,iterations=45)
        stats=residuals(source,target,T)
        trials.append(dict(initial_z_offset=dz,transform=T.tolist(),history=history+history2,
                           singular_values=singular.tolist(),validation=stats))
        print('trial',dz,'rpy deg',Rotation.from_dcm(T[:3,:3]).as_euler('xyz',degrees=True).tolist(),
              'translation',T[:3,3].tolist(),'walls',stats['wall']['reverse'],flush=True)
    best=min(trials,key=lambda a:a['validation']['wall']['reverse']['plane_abs_p90_m']+
             a['validation']['planar']['reverse']['plane_abs_p90_m'])
    T=np.array(best['transform'])
    np.save(OUT/'transform_source_to_surfmap.npy',T)
    np.savetxt(OUT/'transform_source_to_surfmap.txt',T,fmt='%.12f')
    np.savetxt(OUT/'transform_surfmap_to_source.txt',np.linalg.inv(T),fmt='%.12f')
    (OUT/'registration_trials.json').write_text(json.dumps(trials,indent=2)+'\n')
    (OUT/'registration_validation.json').write_text(json.dumps(best['validation'],indent=2)+'\n')


def pcd_header(count,rgb=True):
    fields='x y z rgb' if rgb else 'x y z';nf=4 if rgb else 3
    return ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n'
            'FIELDS %s\nSIZE %s\nTYPE %s\nCOUNT %s\nWIDTH %d\nHEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%
            (fields,' '.join(['4']*nf),' '.join(['F']*nf),' '.join(['1']*nf),count,count)).encode('ascii')


def write_pcd(path,x,rgb=None):
    import numpy as np
    names=('x','y','z') if rgb is None else ('x','y','z','rgb')
    a=np.empty(len(x),dtype=[(n,'<f4') for n in names])
    for j,n in enumerate(names[:3]):a[n]=x[:,j]
    if rgb is not None:a['rgb'].view('<u4')[:]=rgb
    partial=path.with_suffix('.pcd.partial')
    if path.is_symlink() or partial.is_symlink():raise ValueError('Symlink output refused')
    with partial.open('wb') as stream:
        stream.write(pcd_header(len(a),rgb is not None));a.tofile(stream)
    partial.replace(path)


def export(guard):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pcd_io import read_pcd,xyz_array
    from downsample_segmented_map import digest
    T=np.load(OUT/'transform_source_to_surfmap.npy')
    validation=json.loads((OUT/'registration_validation.json').read_text())
    assert np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-10)
    assert abs(np.linalg.det(T[:3,:3])-1)<1e-10
    for kind,overlap in [('wall',.6),('planar',.5)]:
        v=validation[kind]
        if v['target_overlap_1m']<overlap or v['reverse']['plane_abs_p90_m']>.35:
            raise ValueError('Registration validation failed for '+kind)
    original=read_pcd(BOUNDARY);p=xyz_array(original).astype(np.float64);q=transform(p,T)
    output=OUT/'Road_Boundary_in_SurfMap_filtered4.pcd'
    write_pcd(output,q,original['rgb'].view('<u4'))
    write_pcd(OUT/'Road_Boundary_in_SurfMap_filtered4_XYZ.pcd',q)
    after=read_pcd(output);q32=xyz_array(after)
    assert len(after)==len(original) and np.array_equal(after['rgb'].view('<u4'),original['rgb'].view('<u4'))
    assert np.array_equal(q32,q.astype('<f4'))
    roundtrip=transform(q32,np.linalg.inv(T))
    error=np.linalg.norm(roundtrip-p,axis=1)
    inputs=json.loads((OUT/'inputs.json').read_text())
    for record in inputs.values():
        assert digest(Path(record['path']),guard)==record['sha256'],record['path']
    report={'source_map':str(SOURCE),'target_map':str(TARGET),'source_boundary':str(BOUNDARY),
        'output_boundary':str(output),'boundary_points':len(original),'all_boundary_points_retained':True,
        'colors_and_order_preserved':True,'transform_convention':'p_surfmap = R @ p_clean + t; column vectors, meters',
        'source_to_target':T.tolist(),'target_to_source':np.linalg.inv(T).tolist(),
        'euler_xyz_degrees':Rotation.from_dcm(T[:3,:3]).as_euler('xyz',degrees=True).tolist(),
        'quaternion_xyzw':Rotation.from_dcm(T[:3,:3]).as_quat().tolist(),
        'translation_m':T[:3,3].tolist(),'float32_inverse_roundtrip_max_m':float(error.max()),
        'output_sha256':digest(output,guard),'inputs':inputs,'inputs_unchanged':True,
        'launch_or_live_tf_changed':False,'cpu_threads':1,'duty_cycle':.5,'gpu_used':False,
        'method':['non-road source subset, 0.35m geometry voxelization',
                  'local PCA planes and extended static-wall support for global yaw/XY initialization',
                  'wall normals and horizontal static surfaces for 6DOF initialization',
                  'robust normal-compatible point-to-plane registration, balanced vertical/horizontal evidence',
                  'three Z initializations and five coarse yaw initializations; optimization spatial holdout'],
        'validation':validation,
        'limitations':['Existing traversable-area boundary transferred rigidly; not a new physical-kerb detection.',
                       'Source boundary uses a 0.2m raster and includes reviewed inferred road plus map-area limits.',
                       'Target is height-clipped at approximately Z=0.15..5m; transferred boundary may be outside that Z band.',
                       'Residuals are conditional on compatible static correspondences, not guaranteed boundary accuracy.',
                       'Optimization holdout was used during initialization/model comparison; not independent ground truth.',
                       'A single rigid transform cannot eliminate local map deformation or different scene geometry.']}
    (OUT/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ['output_boundary','boundary_points','euler_xyz_degrees','translation_m','float32_inverse_roundtrip_max_m']},indent=2),flush=True)


def visualize(guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from pcd_io import read_pcd,xyz_array
    T=np.load(OUT/'transform_source_to_surfmap.npy')
    source=load_geometry('source');target=load_geometry('target')
    s=source['xyz'];t=target['xyz'];aligned=transform(s,T)
    b=xyz_array(read_pcd(BOUNDARY));bt=transform(b,T)
    # Source road is reference support, not a reclassification of target points.
    raw=read_pcd(SOURCE);pieces=[]
    for first in range(0,len(raw),200000):
        began=time.monotonic();a=raw[first:first+200000]
        pieces.append(xyz_array(a[(a['rgb'].view('<u4')&0xffffff)==255]))
        checkpoint(guard,began)
    road=transform(np.concatenate(pieces)[::3],T)
    fig,axes=plt.subplots(1,3,figsize=(18,9),sharex=True,sharey=True)
    for ax in axes:
        ax.set_aspect('equal');ax.set_xlim(-280,90);ax.set_ylim(-240,240)
        ax.set_xlabel('SurfMap frame X (m)');ax.set_ylabel('Y (m)');ax.grid(alpha=.2)
    for ax,x,title in zip(axes[:2],[s,aligned],['Before alignment','After rigid alignment']):
        ax.scatter(t[::2,0],t[::2,1],s=.15,c='#596069',label='Target SurfMap',rasterized=True)
        m=source['wall'];ax.scatter(x[m,0],x[m,1],s=1,c='#f07816',label='Source wall candidates')
        ax.scatter(t[target['wall'],0],t[target['wall'],1],s=1,c='#0a94d4',label='Target wall candidates')
        ax.set_title(title);ax.legend(markerscale=4,loc='upper right',fontsize=8)
    ax=axes[2];ax.scatter(t[::2,0],t[::2,1],s=.15,c='#777777',label='Target SurfMap',rasterized=True)
    ax.scatter(road[:,0],road[:,1],s=.2,c='#3d64ef',label='Transferred source road reference',rasterized=True)
    ax.scatter(bt[:,0],bt[:,1],s=.5,c='#08c833',label='Transferred boundary',rasterized=True)
    ax.legend(markerscale=5,loc='upper right',fontsize=8);ax.set_title('Boundary in target coordinates')
    fig.tight_layout();fig.savefig(OUT/'alignment_and_boundary_overview.png',dpi=160);plt.close(fig)
    # Selected geographically separated facade regions and a target-frame boundary view.
    centers_source=[(-30.,40.),(-55.,-60.),(-160.,-40.),(-140.,135.)]
    fig,axes=plt.subplots(2,2,figsize=(13,11))
    for ax,center in zip(axes.flat,centers_source):
        center=transform(np.array([[*center,0.]]),T)[0,:2]
        crop=lambda x:np.linalg.norm(x[:,:2]-center,axis=1)<28
        ts=t[crop(t)];ss=aligned[source['planar']&crop(aligned)];bb=bt[crop(bt)]
        ax.scatter(ts[:,0],ts[:,1],s=.6,c='#555555',label='Target measurements')
        ax.scatter(ss[:,0],ss[:,1],s=.6,c='#ee941d',alpha=.65,label='Aligned static source planes')
        ax.scatter(bb[:,0],bb[:,1],s=2,c='#00bb24',label='Transferred boundary')
        ax.set_aspect('equal');ax.set_title('Target XY near (%.1f, %.1f)'%tuple(center));ax.grid(alpha=.2)
        ax.set_xlabel('X (m)');ax.set_ylabel('Y (m)')
    axes[0,0].legend(markerscale=4,fontsize=8)
    fig.tight_layout();fig.savefig(OUT/'local_alignment_checks.png',dpi=160);plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['prepare','coarse','refine','optimize','export','visualize'])
    args=parser.parse_args()
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        globals()[args.stage](guard)

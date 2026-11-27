"""Finite-scope connected-component evidence for airborne red fragments.

No semantic assumption that all disconnected returns are sensor artifacts:
callers must review candidates and protect trees before exporting a subset.
Numerical imports are delayed so workspace resource limits can be activated.
"""
import time


def voxel_components(points, voxel_size, guard=None):
    """Return point labels for 26-connected occupied voxels."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    if voxel_size <= 0:
        raise ValueError('voxel size must be positive')
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('finite Nx3 coordinates required')
    if not len(points):
        return np.empty(0,dtype=np.int32), 0
    began=time.monotonic()
    v=np.floor(points/voxel_size).astype(np.int64)
    v-=v.min(axis=0)-2
    shape=v.max(axis=0)+3
    if np.prod(shape.astype(float))>np.iinfo(np.int64).max:
        raise ValueError('voxel encoding exceeds int64')
    stride=np.array([shape[1]*shape[2],shape[2],1],dtype=np.int64)
    keys=v.dot(stride)
    unique,inv=np.unique(keys,return_inverse=True)
    if guard is not None:guard.checkpoint(time.monotonic()-began)
    rows=[];cols=[]
    for dx in [-1,0,1]:
        for dy in [-1,0,1]:
            for dz in [-1,0,1]:
                offset=int(np.array([dx,dy,dz]).dot(stride))
                if offset<=0:continue
                began=time.monotonic()
                wanted=unique+offset;j=np.searchsorted(unique,wanted)
                ok=j<len(unique);ok[ok]&=unique[j[ok]]==wanted[ok]
                rows.append(np.flatnonzero(ok));cols.append(j[ok])
                if guard is not None:guard.checkpoint(time.monotonic()-began)
    began=time.monotonic()
    row=np.concatenate(rows);col=np.concatenate(cols)
    graph=coo_matrix((np.ones(len(row),np.uint8),(row,col)),shape=(len(unique),len(unique))).tocsr()
    count,lab=connected_components(graph,directed=False)
    result=lab[inv]
    if guard is not None:guard.checkpoint(time.monotonic()-began)
    return result,count


def component_statistics(points,labels,heights,guard=None):
    import numpy as np
    n=int(labels.max())+1 if len(labels) else 0
    low=np.full((n,3),np.inf);high=np.full((n,3),-np.inf)
    hmin=np.full(n,np.inf);hmax=np.full(n,-np.inf)
    for start in range(0,len(points),100000):
        began=time.monotonic();q=points[start:start+100000];lab=labels[start:start+100000]
        for k in range(3):
            np.minimum.at(low[:,k],lab,q[:,k]);np.maximum.at(high[:,k],lab,q[:,k])
        np.minimum.at(hmin,lab,heights[start:start+100000]);np.maximum.at(hmax,lab,heights[start:start+100000])
        if guard is not None:guard.checkpoint(time.monotonic()-began)
    return dict(count=np.bincount(labels,minlength=n),minimum_xyz=low,maximum_xyz=high,
                minimum_height=hmin,maximum_height=hmax)


def removal_from_review(rgb,point_component,approved_components):
    """Explicit component approval never removes a blue point."""
    import numpy as np
    if rgb.shape!=point_component.shape:
        raise ValueError('colors and component labels must align')
    if not np.all((rgb==255)|(rgb==0xff0000)):
        raise ValueError('source must be pure red/blue')
    return (rgb==0xff0000)&np.isin(point_component,approved_components)


def select_road_floating_strip(rgb, footprint, delta_z, ground_connected,
                               grounded_red_distance, canopy_xy_distance,
                               min_height=1.7, max_height=2.2,
                               structure_clearance=2., canopy_clearance=1.5):
    """Remove only the reviewed low floating stripe; tree-height points stay.

    All gates are pointwise: no component-wide deletion may extend outside
    the road. Trees have both connectivity and projected-canopy protection.
    """
    import numpy as np
    arrays=[np.asarray(a) for a in [rgb,footprint,delta_z,ground_connected,
                                   grounded_red_distance,canopy_xy_distance]]
    if not all(a.ndim==1 and a.shape==arrays[0].shape for a in arrays):
        raise ValueError('all evidence arrays must align')
    rgb,footprint,dz,connected,structure_distance,canopy_distance=arrays
    if not 0 < min_height < max_height or min(structure_clearance,canopy_clearance)<=0:
        raise ValueError('positive ordered thresholds required')
    result=np.zeros(rgb.shape,dtype=bool)
    eligible=((rgb==0xff0000)&footprint.astype(bool)&~connected.astype(bool)&
              np.isfinite(dz)&np.isfinite(structure_distance)&np.isfinite(canopy_distance))
    q=np.flatnonzero(eligible)
    result[q]=((dz[q]>min_height)&(dz[q]<=max_height)&
               (structure_distance[q]>structure_clearance)&(canopy_distance[q]>canopy_clearance))
    return result

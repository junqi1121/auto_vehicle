"""Measured local road surface on an XY grid, independent of pose headings.

Import numerical modules only after workspace activation and ResourceGuard.
The caller supplies a reviewed road footprint and height search range; this
module never decides that a polygon is a road from semantics or trajectory.
"""
import time
import numpy as np
from scipy.spatial import cKDTree
from geometry_pipeline import inside_polygons


def boundary_distance(xy, polygon):
    vertices = np.asarray(polygon, dtype=float)
    result = np.full(len(xy), np.inf)
    for a, b in zip(vertices, np.roll(vertices, -1, axis=0)):
        d = b-a
        if np.sum(d*d) < 1.e-12:
            continue
        t = np.clip(np.sum((xy-a)*d, axis=1)/np.sum(d*d), 0., 1.)
        result = np.minimum(result, np.linalg.norm(xy-a-t[:, None]*d, axis=1))
    return result


def polynomial_design(xy, origin):
    x, y = ((xy-np.asarray(origin))/20.).T
    return np.column_stack((np.ones(len(x)), x, y, x*x, x*y, y*y,
                            x*x*y, x*y*y, y*y*y))


def robust_fit(matrix, values, iterations=5, cutoff=.08):
    keep = np.isfinite(values)
    coefficients = np.zeros(matrix.shape[1])
    for _ in range(iterations):
        if keep.sum() < matrix.shape[1]+3:
            return None, keep
        coefficients = np.linalg.lstsq(matrix[keep], values[keep], rcond=None)[0]
        residual = values-matrix.dot(coefficients)
        median = np.median(residual[keep])
        mad = 1.4826*np.median(np.abs(residual[keep]-median))
        limit = min(cutoff, max(.025, 3*mad))
        keep = np.isfinite(values) & (np.abs(residual-median) <= limit)
    return coefficients, keep


def build_measured_grid(points, is_corner, config, guard):
    """Fit robust local planes from spatially balanced SurfMap samples.

    A broad robust polynomial is only an outlier search prior. Final point
    heights come from local measured grid nodes, retaining slope and camber.
    No node is supported by semantics or by an empty interpolated cell.
    """
    polygon = np.asarray(config['road_polygon_xy'], dtype=float)
    zrange = config['surface_search_z_range']
    inside = inside_polygons(points[:, :2], [polygon])
    valid = (inside & ~is_corner & (points[:, 2] >= zrange[0]) &
             (points[:, 2] <= zrange[1]))
    ids = np.flatnonzero(valid)
    # Leave observed curb transitions out of the floor fit.
    valid_ids = []
    for first in range(0, len(ids), 50000):
        began=time.monotonic(); take=ids[first:first+50000]
        valid_ids.append(take[boundary_distance(points[take, :2], polygon) >= .12])
        guard.checkpoint(time.monotonic()-began)
    ids = np.concatenate(valid_ids) if valid_ids else np.empty(0,dtype=np.int64)
    if len(ids) < 100:
        raise ValueError('Insufficient measured SurfMap points inside road footprint')
    raw = points[ids, :3].astype(float)
    began=time.monotonic()
    spacing = float(config.get('sample_cell_m', .25))
    origin = np.floor(raw[:, :2].min(axis=0)/spacing)*spacing
    ij = np.floor((raw[:, :2]-origin)/spacing).astype(np.int64)
    n_x = int(ij[:, 0].max()+1)
    keys = ij[:, 0]+n_x*ij[:, 1]
    order = np.argsort(keys, kind='stable')
    unique, starts, counts = np.unique(keys[order], return_index=True, return_counts=True)
    representatives = np.empty((len(unique), 3))
    for k, (start, count) in enumerate(zip(starts, counts)):
        representatives[k] = np.median(raw[order[start:start+count]], axis=0)
    guard.checkpoint(time.monotonic()-began)
    # Spatial balancing prevents a dense pole/vehicle surface dominating a fit.
    prior_origin = np.mean(polygon, axis=0)
    matrix = polynomial_design(representatives[:, :2], prior_origin)
    began=time.monotonic()
    coefficients, prior_inliers = robust_fit(matrix, representatives[:, 2], cutoff=.12)
    if coefficients is None:
        raise ValueError('Road search prior could not be fitted')
    coarse_residual = representatives[:, 2]-matrix.dot(coefficients)
    accepted = np.abs(coarse_residual) <= float(config.get('prior_search_tolerance_m', .18))
    samples = representatives[accepted]
    tree = cKDTree(samples[:, :2])
    step = float(config.get('grid_step_m', .5))
    radius = float(config.get('node_radius_m', 1.0))
    lo = np.floor(polygon.min(axis=0)/step)*step-step
    hi = np.ceil(polygon.max(axis=0)/step)*step+step
    xs = np.arange(lo[0], hi[0]+step*.25, step)
    ys = np.arange(lo[1], hi[1]+step*.25, step)
    gx, gy = np.meshgrid(xs, ys)
    xy = np.column_stack((gx.ravel(), gy.ravel()))
    z = np.full(len(xy), np.nan)
    support = np.zeros(len(xy), dtype=np.int32)
    rough = np.full(len(xy), np.nan)
    slopes = np.full((len(xy), 2), np.nan)
    guard.checkpoint(time.monotonic()-began)
    for first in range(0, len(xy), 80):
        began=time.monotonic()
        for j in range(first, min(first+80, len(xy))):
            near = tree.query_ball_point(xy[j], radius)
            if len(near) < 8:
                continue
            local = samples[near]
            delta = local[:, :2]-xy[j]
            if np.linalg.eigvalsh(np.cov(delta.T))[0] < .015:
                continue
            mat = np.column_stack((delta, np.ones(len(local))))
            plane, keep = robust_fit(mat, local[:, 2], cutoff=.07)
            if plane is None or keep.sum() < 7:
                continue
            residual = local[keep, 2]-mat[keep].dot(plane)
            mad = 1.4826*np.median(np.abs(residual-np.median(residual)))
            if mad > float(config.get('max_roughness_m', .035)):
                continue
            if np.linalg.norm(plane[:2]) > float(config.get('max_surface_slope', .25)):
                continue
            z[j] = plane[2]; rough[j] = mad; support[j] = int(keep.sum()); slopes[j] = plane[:2]
        guard.checkpoint(time.monotonic()-began)
    began=time.monotonic()
    grid = np.column_stack((xy, z))
    triangles = []
    for row in range(len(ys)-1):
        for col in range(len(xs)-1):
            a=row*len(xs)+col; b=a+1; c=a+len(xs); d=c+1
            for corners in ((a,b,d), (a,d,c)):
                triangle=grid[list(corners)]
                if not np.isfinite(triangle).all():
                    continue
                plane=np.linalg.solve(np.column_stack((triangle[:, :2]-triangle[0,:2], np.ones(3))),triangle[:,2])
                if np.linalg.norm(plane[:2]) <= float(config.get('max_surface_slope', .25)):
                    triangles.append(triangle)
    guard.checkpoint(time.monotonic()-began)
    if not triangles:
        raise ValueError('No measured surface triangles')
    details = {'xy':xy,'z':z,'support':support,'roughness':rough,'slopes':slopes,
               'samples':samples,'prior_origin':prior_origin,'prior_coefficients':coefficients}
    report = {'surf_points_in_footprint':len(raw),'spatially_balanced_cells':len(representatives),
              'prior_retained_sample_cells':len(samples),'grid_nodes':len(grid),
              'supported_nodes':int(np.isfinite(z).sum()),'triangles':len(triangles),
              'sample_cell_m':spacing,'grid_step_m':step,'node_radius_m':radius,
              'prior_role':'Broad outlier search only; final floor is locally measured.',
              'prior_fit_abs_residual_q50_q95_m':np.quantile(np.abs(coarse_residual[prior_inliers]),[.5,.95]).tolist(),
              'valid_node_median_roughness_m':float(np.nanmedian(rough))}
    return np.asarray(triangles), details, report

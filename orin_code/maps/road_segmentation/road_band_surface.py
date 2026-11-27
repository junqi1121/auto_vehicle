"""Bounded XY support and local Z interpolation from accepted blue road points.

This module never expands a road by a nearest-neighbor disk, recolors points,
or treats a whole-map convex hull as road. Imports are delayed for ResourceGuard.
"""
import time


class RoadBandSurface:
    def __init__(self, blue, guard=None, cell_size=.10, max_edge=2.,
                 max_radius=1., max_cell_z_span=.35):
        import numpy as np
        from scipy.spatial import Delaunay, cKDTree
        from scipy.spatial.qhull import QhullError
        blue = np.asarray(blue, dtype=float)
        if blue.ndim != 2 or blue.shape[1] != 3 or not np.isfinite(blue).all():
            raise ValueError('blue must be finite Nx3')
        if min(cell_size, max_edge, max_radius, max_cell_z_span) <= 0:
            raise ValueError('surface thresholds must be positive')
        self.parameters = dict(cell_size_m=cell_size, maximum_edge_m=max_edge,
                               maximum_circumradius_m=max_radius,
                               maximum_cell_z_span_m=max_cell_z_span)
        self.triangulation = None
        self.raw_tree = cKDTree(blue[:, :2]) if len(blue) else None
        self.vertices = np.empty((0, 3)); self.valid = np.zeros(0, bool)
        self.statistics = {'raw_blue_points': len(blue), 'vertices': 0, 'triangles': 0, 'accepted_triangles': 0}
        if len(blue) < 3:
            return
        began = time.monotonic()
        cells = np.floor(blue[:, :2]/cell_size).astype(np.int64)
        cells -= cells.min(axis=0)
        key = cells[:, 0]*(int(cells[:, 1].max())+1)+cells[:, 1]
        order = np.lexsort((blue[:, 2], key))
        _, starts, counts = np.unique(key[order], return_index=True, return_counts=True)
        # Keep one ACTUAL blue return at median height per cell, not a synthetic
        # cell center that might move a boundary across a curb.
        chosen = order[starts+counts//2]
        self.vertices = blue[chosen].copy()
        span = blue[order[starts+counts-1], 2]-blue[order[starts], 2]
        vertex_valid = span <= max_cell_z_span
        if guard:
            guard.checkpoint(time.monotonic()-began)
        if len(chosen) < 3:
            return
        began = time.monotonic()
        try:
            self.triangulation = Delaunay(self.vertices[:, :2])
        except QhullError:
            return
        tri = self.vertices[self.triangulation.simplices]
        side = tri[:, [1, 2, 0]]-tri
        length = np.linalg.norm(side[:, :, :2], axis=2)
        a = tri[:, 1, :2]-tri[:, 0, :2]
        b = tri[:, 2, :2]-tri[:, 0, :2]
        twice_area = np.abs(a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0])
        radius = np.full(len(tri), np.inf)
        good_area = twice_area > 1.e-10
        radius[good_area] = np.prod(length[good_area], axis=1)/(2*twice_area[good_area])
        self.valid = (good_area & (length.max(axis=1) <= max_edge) & (radius <= max_radius) &
                      vertex_valid[self.triangulation.simplices].all(axis=1) &
                      (np.abs(side[:, :, 2]) <= .15+.35*length).all(axis=1))
        self.statistics = dict(raw_blue_points=len(blue), vertices=len(chosen),
                               ambiguous_height_cells=int((~vertex_valid).sum()), triangles=len(tri),
                               accepted_triangles=int(self.valid.sum()),
                               supported_area_m2=float(.5*twice_area[self.valid].sum()),
                               triangle_max_edge_quantiles_m=np.quantile(length.max(axis=1), [.5, .95, .99]).tolist())
        if guard:
            guard.checkpoint(time.monotonic()-began)

    def query(self, xy):
        """Return (local_road_z, supported). No extrapolation outside a triangle."""
        import numpy as np
        xy = np.asarray(xy, dtype=float)
        if xy.ndim != 2 or xy.shape[1] != 2:
            raise ValueError('xy must be Nx2')
        z = np.full(len(xy), np.nan); support = np.zeros(len(xy), bool)
        if self.triangulation is None:
            return z, support
        ids = np.flatnonzero(np.isfinite(xy).all(axis=1))
        distance, _ = self.raw_tree.query(xy[ids], k=1,
                                        distance_upper_bound=self.parameters['maximum_circumradius_m']+1.e-8)
        ids = ids[np.isfinite(distance)]
        simplex = self.triangulation.find_simplex(xy[ids])
        inside = simplex >= 0
        inside[inside] &= self.valid[simplex[inside]]
        selected = ids[inside]; simplex = simplex[inside]
        transform = self.triangulation.transform[simplex]
        weights = np.einsum('nij,nj->ni', transform[:, :2], xy[selected]-transform[:, 2])
        weights = np.column_stack((weights, 1-weights.sum(axis=1)))
        z[selected] = np.sum(weights*self.vertices[self.triangulation.simplices[simplex], 2], axis=1)
        support[selected] = np.isfinite(z[selected])
        return z, support


class ReviewedRoadBoundaries:
    """Reuse confirmed XY limits; no red-label history is an obstacle veto."""
    def __init__(self, root):
        import json
        self.configs = {name: json.loads((root/(name+'_constraint.json')).read_text())
                        for name in ['lawn_boundary', 'curved_curb', 'entry_boundary',
                                     'east_access', 'surface_continuity']}

    def excluded(self, xy):
        import numpy as np
        from geometry_pipeline import inside_polygons
        from curved_curb_barrier import project_curved_curb
        xy = np.asarray(xy, dtype=float)
        excluded = np.zeros(len(xy), bool)
        # Scope/polygon end caps are plotting cutoffs, not physical curbs.
        # Only finite reviewed side chains can veto a road query here.
        for name in ['entry_boundary', 'east_access', 'surface_continuity']:
            cfg = self.configs[name]
            scope = inside_polygons(xy, [cfg['scope_polygon_xy']])
            ids = np.flatnonzero(scope)
            inside = inside_polygons(xy[ids], [cfg['road_polygon_xy']])
            if name == 'entry_boundary':
                from refine_entry_boundary import apply_entry_boundary
                dummy = np.column_stack((xy[ids], np.zeros(len(ids))))
                _, reason, _, _, _, _ = apply_entry_boundary(dummy, np.full(len(ids), 2, np.uint8), cfg)
                excluded[ids] |= reason > 0
            else:
                for chain in cfg.get('verified_curb_polylines_nonroad_right', []):
                    p = project_curved_curb(xy[ids], chain)
                    eligible = p['in_range'] & (p['distance'] <= cfg.get('max_boundary_distance_m', 5.))
                    outside = ~inside & (p['signed_distance'] >= 0)
                    margin = inside & (p['signed_distance'] >= -cfg['curb_inset_m']) & (p['signed_distance'] <= 0)
                    excluded[ids] |= eligible & (outside | margin)
                chains = cfg.get('reviewed_uncertain_platform_connections_nonroad_right', [])
                distances = cfg.get('uncertain_platform_review_distances_m', [2.5]*len(chains))
                for chain, distance in zip(chains, distances):
                    p = project_curved_curb(xy[ids], chain)
                    excluded[ids] |= (~inside & p['in_range'] & (p['distance'] <= distance) &
                                      (p['signed_distance'] >= 0))
        cfg = self.configs['lawn_boundary']
        ids = np.flatnonzero(inside_polygons(xy, [cfg['scope_polygon_xy']]))
        paved = inside_polygons(xy[ids], cfg.get('protected_paved_polygons_xy', []))
        local = np.zeros(len(ids), bool)
        for region in cfg['lawn_regions']:
            local |= inside_polygons(xy[ids], [region['polygon_xy']])
            local |= inside_polygons(xy[ids], region.get('uncertain_boundary_polygons_xy', []))
            for chain in region.get('physical_curb_polylines_xy', []):
                p = project_curved_curb(xy[ids], chain)
                local |= p['in_range'] & (p['distance'] <= cfg['boundary_margin_m'])
        excluded[ids] |= local & ~paved
        cfg = self.configs['curved_curb']
        ids = np.flatnonzero(inside_polygons(xy, [cfg['scope_polygon']]))
        if len(ids):
            p = project_curved_curb(xy[ids], cfg['vertices_xy'])
            excluded[ids] |= p['in_range'] & (p['signed_distance'] >= -cfg['boundary_margin_m'])
        return excluded


def select_red_band(points, labels, floor, support, excluded=None, half_height=1.7):
    """Select ALL red returns in a supported vertical band, including objects."""
    import numpy as np
    if not np.isfinite(half_height) or half_height <= 0:
        raise ValueError('half_height must be positive and finite')
    points = np.asarray(points); labels = np.asarray(labels)
    floor = np.asarray(floor); support = np.asarray(support, bool)
    result = np.zeros(len(points), bool)
    ids = np.flatnonzero((labels != 2) & support & np.isfinite(floor) & np.isfinite(points[:, 2]))
    result[ids] = np.abs(points[ids, 2]-floor[ids]) <= half_height+1.e-8
    if excluded is not None:
        result &= ~np.asarray(excluded, bool)
    return result

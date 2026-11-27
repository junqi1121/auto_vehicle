"""Continuous, height-aware road surfaces between adjacent route sections.

Import after workspace_runtime.activate() and creation of ResourceGuard.  This
module has no I/O or process configuration.  The caller must validate the mesh
against measured ground and curb geometry before accepting road points.
"""

from collections import defaultdict
import math

import numpy as np


def _section_profile(record):
    u = np.asarray(record.get('profile_u', ()), dtype=float)
    z = np.asarray(record.get('profile_z', ()), dtype=float)
    if (u.ndim != 1 or u.shape != z.shape or len(u) < 2 or
            not np.isfinite(u).all() or not np.all(np.diff(u) > 0)):
        return None
    return u, z


def _known_interval(profile, first, last):
    """Do not jump over even a narrow unknown profile interval."""
    u, z = profile
    endpoints = np.interp([first, last], u, z, left=np.nan, right=np.nan)
    if not np.isfinite(endpoints).all():
        return False
    inside = (u > first) & (u < last)
    return bool(np.isfinite(z[inside]).all())


def _triangle_quality(triangle, minimum_twice_area, max_slope):
    a, b = triangle[1] - triangle[0], triangle[2] - triangle[0]
    det = a[0]*b[1] - a[1]*b[0]
    # A connected route advances along forward, with positive u to its left.
    # Negative determinants indicate a folded mesh, not another valid surface.
    if det < minimum_twice_area:
        return 'fold_or_degenerate'
    gx = (a[2]*b[1] - b[2]*a[1]) / det
    gy = (a[0]*b[2] - b[0]*a[2]) / det
    if math.hypot(gx, gy) > max_slope:
        return 'surface_slope'
    return None


def build_surface_mesh(records, lateral_spacing=.30, boundary_inset=.15,
                       max_station_distance=1.6, max_heading_change_deg=25.,
                       max_slope=.45, minimum_twice_area=1.e-5):
    """Return ``(triangles[N,3,3], metadata)`` for compatible neighboring stations.

    Corresponding normalized lateral fractions join the two measured road
    intervals.  Invalid stations remain in the sequence, preventing a bridge
    across missing sections.  Chain and branch identities are never joined.
    The surface follows the supplied profile heights at station centers; it
    is not a planar fill, an extrapolation, or a synthetic point cloud.
    """
    if lateral_spacing <= 0 or boundary_inset < 0 or max_station_distance <= 0:
        raise ValueError('mesh spacing/distance must be positive; inset nonnegative')
    if not 0 < max_heading_change_deg < 90 or max_slope <= 0 or minimum_twice_area <= 0:
        raise ValueError('invalid mesh heading, slope, or area threshold')
    grouped = defaultdict(list)
    for position, record in enumerate(records):
        key = (record.get('chain_id', 0), bool(record.get('branch', False)),
               record.get('branch_id', None))
        grouped[key].append((position, record))
    triangles, pairs, confidences = [], [], []
    rejected = defaultdict(int)
    station_pairs = 0
    accepted_pairs = 0
    cosine_limit = math.cos(math.radians(max_heading_change_deg))
    for group in grouped.values():
        group = sorted(group, key=lambda item: (float(item[1].get('s', item[1].get('index', item[0]))),
                                                int(item[1].get('index', item[0]))))
        for (pa, first), (pb, second) in zip(group[:-1], group[1:]):
            station_pairs += 1
            if not first.get('valid', False) or not second.get('valid', False):
                rejected['invalid_station'] += 1
                continue
            ca = np.asarray(first['center'], dtype=float)[:2]
            cb = np.asarray(second['center'], dtype=float)[:2]
            fa = np.asarray(first['forward'], dtype=float)[:2]
            fb = np.asarray(second['forward'], dtype=float)[:2]
            la = np.asarray(first['lateral'], dtype=float)[:2]
            lb = np.asarray(second['lateral'], dtype=float)[:2]
            if not np.isfinite(np.r_[ca, cb, fa, fb, la, lb]).all():
                rejected['invalid_geometry'] += 1
                continue
            norms = [np.linalg.norm(v) for v in (fa, fb, la, lb)]
            if min(norms) < 1.e-6:
                rejected['invalid_geometry'] += 1
                continue
            fa, fb, la, lb = [v / length for v, length in zip((fa, fb, la, lb), norms)]
            displacement = cb - ca
            distance = np.linalg.norm(displacement)
            arc_gap = (float(second['s']) - float(first['s'])
                       if 's' in first and 's' in second else distance)
            if distance > max_station_distance or arc_gap > max_station_distance or distance < .05 or arc_gap <= 0:
                rejected['station_gap_or_degenerate'] += 1
                continue
            if (np.dot(fa, fb) < cosine_limit or np.dot(la, lb) < cosine_limit or
                    np.dot(displacement, fa) <= 0 or np.dot(displacement, fb) <= 0):
                rejected['incompatible_direction'] += 1
                continue
            # The lateral vectors must point left, rather than reverse a quad.
            if (fa[0]*la[1] - fa[1]*la[0] < .8 or
                    fb[0]*lb[1] - fb[1]*lb[0] < .8):
                rejected['invalid_geometry'] += 1
                continue
            ra, ea = float(first['road_right'])+boundary_inset, float(first['road_left'])-boundary_inset
            rb, eb = float(second['road_right'])+boundary_inset, float(second['road_left'])-boundary_inset
            if not np.isfinite([ra, ea, rb, eb]).all() or ra >= ea or rb >= eb:
                rejected['empty_road_interval'] += 1
                continue
            profile_a, profile_b = _section_profile(first), _section_profile(second)
            if profile_a is None or profile_b is None:
                rejected['invalid_profile'] += 1
                continue
            intervals = max(1, int(math.ceil(max(ea-ra, eb-rb) / lateral_spacing)))
            fractions = np.linspace(0., 1., intervals+1)
            ua, ub = ra + fractions*(ea-ra), rb + fractions*(eb-rb)
            za = np.interp(ua, *profile_a, left=np.nan, right=np.nan)
            zb = np.interp(ub, *profile_b, left=np.nan, right=np.nan)
            va = np.column_stack([ca[0]+ua*la[0], ca[1]+ua*la[1], za])
            vb = np.column_stack([cb[0]+ub*lb[0], cb[1]+ub*lb[1], zb])
            before = len(triangles)
            pair = (int(first.get('index', pa)), int(second.get('index', pb)))
            confidence = min(float(first.get('confidence', .7)), float(second.get('confidence', .7)))
            for j in range(intervals):
                if not (_known_interval(profile_a, ua[j], ua[j+1]) and
                        _known_interval(profile_b, ub[j], ub[j+1])):
                    rejected['unknown_profile_interval'] += 1
                    continue
                pieces = (np.array([va[j], vb[j], vb[j+1]]),
                          np.array([va[j], vb[j+1], va[j+1]]))
                reasons = [_triangle_quality(t, minimum_twice_area, max_slope) for t in pieces]
                reason = next((reason for reason in reasons if reason), None)
                if reason:
                    rejected[reason] += 1
                    continue
                triangles.extend(pieces)
                pairs.extend((pair, pair))
                confidences.extend((confidence, confidence))
            accepted_pairs += int(len(triangles) > before)
    triangles = np.asarray(triangles, dtype=float).reshape((-1, 3, 3))
    metadata = {
        'triangle_station_pairs': np.asarray(pairs, dtype=np.int64).reshape((-1, 2)),
        'triangle_confidence': np.asarray(confidences, dtype=float),
        'triangle_count': len(triangles), 'station_pairs_considered': station_pairs,
        'station_pairs_accepted': accepted_pairs, 'group_count': len(grouped),
        'rejections': dict(rejected),
        'parameters': {'lateral_spacing_m': lateral_spacing, 'boundary_inset_m': boundary_inset,
                       'max_station_distance_m': max_station_distance,
                       'max_heading_change_deg': max_heading_change_deg,
                       'max_slope': max_slope, 'minimum_twice_area_m2': minimum_twice_area},
    }
    return triangles, metadata


class TriangleSurfaceIndex:
    """Small spatial-bin index for chunked, non-extrapolating XY queries."""

    def __init__(self, triangles, bin_size=2.):
        triangles = np.asarray(triangles, dtype=float)
        if triangles.shape != (len(triangles), 3, 3):
            raise ValueError('triangles must have shape (N, 3, 3)')
        if bin_size <= 0:
            raise ValueError('bin_size must be positive')
        self.bin_size = float(bin_size)
        self.bins = defaultdict(list)
        a = triangles[:, 1, :2] - triangles[:, 0, :2]
        b = triangles[:, 2, :2] - triangles[:, 0, :2]
        determinants = a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]
        # External callers may supply arbitrary orientation. Both orientations
        # are valid for querying; nonfinite and zero-area triangles are ignored.
        usable = np.isfinite(triangles).all(axis=(1, 2)) & (np.abs(determinants) > 1.e-10)
        self.discarded_triangles = int((~usable).sum())
        self.triangles = triangles[usable]
        self.a, self.b, self.determinants = a[usable], b[usable], determinants[usable]
        for i, triangle in enumerate(self.triangles):
            lo = np.floor(triangle[:, :2].min(axis=0)/self.bin_size).astype(int)
            hi = np.floor(triangle[:, :2].max(axis=0)/self.bin_size).astype(int)
            for x in range(lo[0], hi[0]+1):
                for y in range(lo[1], hi[1]+1):
                    self.bins[(x, y)].append(i)

    def query(self, xy, layer_conflict=.15, barycentric_tolerance=1.e-9):
        """Return z/support/conflict/count and the min/max predicted heights.

        ``z`` is NaN when unsupported or when overlapping surfaces differ by
        more than layer_conflict. Shared edges do not count as independent
        measurements: triangle_count is diagnostic only. The caller applies
        its point-height tolerance and independent measured-ground checks.
        """
        xy = np.asarray(xy, dtype=float)
        if xy.ndim != 2 or xy.shape[1] != 2:
            raise ValueError('xy must have shape (M, 2)')
        if layer_conflict < 0 or barycentric_tolerance < 0:
            raise ValueError('query tolerances must be nonnegative')
        z_min = np.full(len(xy), np.inf)
        z_max = np.full(len(xy), -np.inf)
        count = np.zeros(len(xy), dtype=np.int32)
        valid_ids = np.flatnonzero(np.isfinite(xy).all(axis=1))
        if len(valid_ids) and len(self.triangles):
            bins = np.floor(xy[valid_ids]/self.bin_size).astype(np.int64)
            unique, inverse = np.unique(bins, axis=0, return_inverse=True)
            order = np.argsort(inverse, kind='stable')
            starts = np.r_[0, np.cumsum(np.bincount(inverse, minlength=len(unique)))]
            for group_id, cell in enumerate(unique):
                members = self.bins.get(tuple(cell), ())
                if not members:
                    continue
                ids = valid_ids[order[starts[group_id]:starts[group_id+1]]]
                for triangle_id in members:
                    triangle = self.triangles[triangle_id]
                    d = xy[ids] - triangle[0, :2]
                    a, b = self.a[triangle_id], self.b[triangle_id]
                    det = self.determinants[triangle_id]
                    v = (d[:, 0]*b[1] - d[:, 1]*b[0]) / det
                    w = (a[0]*d[:, 1] - a[1]*d[:, 0]) / det
                    hit = ((v >= -barycentric_tolerance) & (w >= -barycentric_tolerance) &
                           (v+w <= 1.+barycentric_tolerance))
                    selected = ids[hit]
                    z = (triangle[0, 2] + v[hit]*(triangle[1, 2]-triangle[0, 2]) +
                         w[hit]*(triangle[2, 2]-triangle[0, 2]))
                    z_min[selected] = np.minimum(z_min[selected], z)
                    z_max[selected] = np.maximum(z_max[selected], z)
                    count[selected] += 1
        observed = count > 0
        conflict = np.zeros(len(xy), dtype=bool)
        conflict[observed] = (z_max[observed]-z_min[observed]) > layer_conflict
        support = observed & ~conflict
        z = np.full(len(xy), np.nan)
        z[support] = .5*(z_min[support]+z_max[support])
        z_min[~observed] = np.nan
        z_max[~observed] = np.nan
        return {'z': z, 'support': support, 'conflict': conflict,
                'triangle_count': count, 'z_min': z_min, 'z_max': z_max}

"""Repair a section's measured floor profile using a trajectory height prior.

The expected height selects the central surface layer; it is never a label or
an invented point. Transverse profiles follow locally supported height modes,
so a banked wide road is not compared to one global height threshold. No I/O,
parallel workers, or input mutation is performed by this module.
"""

from copy import deepcopy
from dataclasses import dataclass, fields, replace
import math

import numpy as np


@dataclass(frozen=True)
class RepairConfig:
    longitudinal_half_window: float = 1.5
    lateral_bin: float = .20
    lateral_search: float = 18.
    central_half_width: float = .75
    central_prior_band: float = .13
    min_central_points: int = 12
    central_fit_tolerance: float = .075
    max_central_roughness: float = .065
    max_central_prior_error: float = .09
    max_longitudinal_slope: float = .20
    max_road_cross_slope: float = .12
    min_profile_support: int = 5
    profile_mode_bin: float = .04
    min_profile_mode_fraction: float = .20
    max_profile_roughness: float = .055
    profile_height_band: float = .85


def _config(config):
    if config is None:
        return RepairConfig()
    if isinstance(config, RepairConfig):
        return config
    accepted = {item.name for item in fields(RepairConfig)}
    if isinstance(config, dict):
        unknown = set(config) - accepted
        if unknown:
            raise ValueError('Unknown profile repair configuration: '+str(sorted(unknown)))
        return RepairConfig(**config)
    # A CurbConfig may be supplied; its broad central prior must not override
    # this repair's deliberately narrow layer constraint.
    shared = {key: getattr(config, key) for key in accepted
              if hasattr(config, key) and key != 'central_prior_band'}
    return RepairConfig(**shared)


def _mad(values):
    return float(1.4826*np.median(np.abs(values-np.median(values))))


def _fit_plane(local, expected, cfg):
    candidates = ((np.abs(local[:, 1]) <= cfg.central_half_width) &
                  (np.abs(local[:, 2]-expected) <= cfg.central_prior_band))
    ids = np.flatnonzero(candidates)
    if len(ids) < cfg.min_central_points:
        return None, 'insufficient_measured_central_ground'
    values = local[ids]
    design = np.column_stack((values[:, :2], np.ones(len(values))))
    # Rank-deficient central samples still constrain longitudinal detrending
    # when they span one horizontal axis; the unconstrained slope is zero.
    spans = np.ptp(values[:, :2], axis=0)
    columns = [i for i in range(2) if spans[i] >= .15] + [2]
    if len(columns) < 2:
        return None, 'central_ground_has_no_horizontal_extent'
    # Select the supported mode closest to the expected floor before fitting.
    # Fitting all prior-band points could average two different ground layers.
    mode = _nearest_supported_layer(values[:, 2], expected,
                                    replace(cfg, min_profile_support=cfg.min_central_points,
                                            max_profile_roughness=cfg.max_central_roughness))
    if mode is None:
        return None, 'no_supported_central_height_mode'
    selected = np.zeros(len(values), dtype=bool)
    selected[mode[2]] = True
    coefficients = np.array([0., 0., expected])
    for iteration in range(6):
        active = design[selected][:, columns]
        fitted, _, rank, _ = np.linalg.lstsq(active, values[selected, 2], rcond=None)
        if rank < len(columns):
            # Collinear XY data cannot determine two separate slopes.
            axis = int(np.argmax(spans))
            columns = [axis, 2]
            active = design[selected][:, columns]
            fitted, _, rank, _ = np.linalg.lstsq(active, values[selected, 2], rcond=None)
            if rank < 2:
                return None, 'degenerate_measured_central_ground'
        coefficients[:] = 0.
        coefficients[columns] = fitted
        residual = values[:, 2]-design@coefficients
        center = float(np.median(residual[selected]))
        threshold = min(cfg.central_fit_tolerance, max(.025, 2.5*_mad(residual[selected])))
        next_selected = np.abs(residual-center) <= threshold
        if next_selected.sum() < cfg.min_central_points:
            return None, 'insufficient_robust_central_inliers'
        if np.array_equal(next_selected, selected):
            break
        selected = next_selected
    # Refit after the final inlier update so all reported values refer to the
    # same measured subset.
    fitted, _, rank, _ = np.linalg.lstsq(design[selected][:, columns], values[selected, 2], rcond=None)
    coefficients[:] = 0.
    coefficients[columns] = fitted
    residual = values[selected, 2]-design[selected]@coefficients
    roughness = _mad(residual)
    if abs(coefficients[2]-expected) > cfg.max_central_prior_error:
        return None, 'measured_floor_disagrees_with_trajectory_height'
    if (abs(coefficients[0]) > cfg.max_longitudinal_slope or
            abs(coefficients[1]) > cfg.max_road_cross_slope):
        return None, 'implausible_central_ground_slope'
    if roughness > cfg.max_central_roughness:
        return None, 'measured_central_ground_too_rough'
    return (coefficients, ids[selected], roughness), 'ok'


def _nearest_supported_layer(values, expected, cfg):
    possible = np.flatnonzero(np.abs(values-expected) <= cfg.profile_height_band)
    if len(possible) < cfg.min_profile_support:
        return None
    heights = values[possible]
    origin = math.floor(float(heights.min())/cfg.profile_mode_bin)*cfg.profile_mode_bin
    bins = np.floor((heights-origin)/cfg.profile_mode_bin).astype(np.int32)
    counts = np.bincount(bins)
    smooth = np.convolve(counts, np.ones(3, dtype=np.int32), mode='full')[1:-1]
    threshold = max(cfg.min_profile_support,
                    int(math.ceil(smooth.max()*cfg.min_profile_mode_fraction)))
    # A candidate must be a local density maximum. This avoids selecting the
    # nearest sparse leading edge of a real height layer.
    peaks = np.flatnonzero((smooth >= threshold) &
                          (smooth >= np.r_[0, smooth[:-1]]) &
                          (smooth >= np.r_[smooth[1:], 0]))
    candidates = []
    for peak in peaks:
        selected = np.abs(bins-peak) <= 1
        if selected.sum() < cfg.min_profile_support:
            continue
        height = float(np.median(heights[selected]))
        selected &= np.abs(heights-height) <= cfg.central_fit_tolerance
        if selected.sum() < cfg.min_profile_support:
            continue
        height = float(np.median(heights[selected]))
        roughness = _mad(heights[selected])
        if roughness <= cfg.max_profile_roughness:
            candidates.append((abs(height-expected), -int(selected.sum()),
                               height, roughness, possible[selected]))
    if not candidates:
        return None
    best = min(candidates, key=lambda item: item[:2])
    return best[2], best[3], best[4]


def repair_profile(surface, record, expected_ground_z, config=None):
    """Return a copied record with a repaired, measured cross-section profile.

    ``profile_source_indices`` contains row indices into the supplied surface
    array, one list per lateral bin; it is empty for unobserved bins. A failed
    fit returns NaN heights and ``profile_repair.success=False``. Existing curb
    classifications are cleared because they depended on the previous plane.
    """
    cfg = _config(config)
    if not math.isfinite(float(expected_ground_z)):
        raise ValueError('expected_ground_z must be finite')
    points = np.asarray(surface)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError('surface must have shape N x >=3')
    points = np.asarray(points[:, :3], dtype=float)
    center = np.asarray(record['center'], dtype=float)
    forward = np.asarray(record['forward'], dtype=float)
    if center.shape != (3,) or forward.shape != (2,) or not np.isfinite(center).all() or not np.isfinite(forward).all():
        raise ValueError('record center and forward must be finite XYZ/XY')
    length = np.linalg.norm(forward)
    if length < 1e-8:
        raise ValueError('record forward cannot be zero')
    forward = forward/length
    lateral = np.array([-forward[1], forward[0]])
    delta = points[:, :2]-center[:2]
    local = np.column_stack((delta@forward, delta@lateral, points[:, 2]))
    keep = (np.isfinite(local).all(axis=1) &
            (np.abs(local[:, 0]) <= cfg.longitudinal_half_window) &
            (np.abs(local[:, 1]) < cfg.lateral_search))
    source_ids = np.flatnonzero(keep)
    local = local[keep]
    out = deepcopy(record)
    u = np.arange(-cfg.lateral_search+cfg.lateral_bin/2., cfg.lateral_search, cfg.lateral_bin)
    out.update(forward=forward, lateral=lateral, profile_u=u,
               profile_z=np.full(len(u), np.nan), profile_support=np.zeros(len(u), dtype=np.int32),
               profile_roughness=np.full(len(u), np.nan), profile_source_indices=[[] for _ in u],
               plane=np.full(3, np.nan), ground_normal=np.full(3, np.nan), central_support=0,
               central_roughness=float('nan'), valid=False, geometric_valid=False,
               sequence_supported=False, observed=True, interpolated=False,
               left_candidates=[], right_candidates=[], pair_candidates=[], selected_pair=None,
               road_left=float('nan'), road_right=float('nan'), road_width=float('nan'),
               left_boundary_z=float('nan'), right_boundary_z=float('nan'),
               left_valid=False, right_valid=False, confidence=0.,
               boundary_confidence={'left': 0., 'right': 0.})
    diagnostic = {'success': False, 'expected_ground_z': float(expected_ground_z),
                  'previous_reason': record.get('reason'),
                  'source_indices_basis': 'row indices in supplied SurfMap neighborhood',
                  'method': 'robust measured central fit with narrow height prior; locally followed height modes'}
    out['profile_repair'] = diagnostic
    fitted, reason = _fit_plane(local, float(expected_ground_z), cfg)
    if fitted is None:
        out['reason'] = 'trajectory_profile_repair_failed: '+reason
        return out
    plane, central_ids, roughness = fitted
    out.update(plane=plane, central_support=len(central_ids), central_roughness=roughness)
    gradient = plane[0]*forward+plane[1]*lateral
    normal = np.r_[-gradient, 1.]
    out['ground_normal'] = normal/np.linalg.norm(normal)
    corrected = local[:, 2]-plane[0]*local[:, 0]
    slots = np.floor((local[:, 1]+cfg.lateral_search)/cfg.lateral_bin).astype(np.int32)
    for side in (-1., 1.):
        order = np.flatnonzero(side*u > 0)
        order = order[np.argsort(abs(u[order]))]
        previous = []
        for index in order:
            expected = plane[2]+plane[1]*u[index]
            if previous:
                last_u, last_z = previous[-1]
                slope = plane[1]
                if len(previous) >= 2:
                    before_u, before_z = previous[-2]
                    slope = np.clip((last_z-before_z)/(last_u-before_u),
                                    -cfg.max_road_cross_slope, cfg.max_road_cross_slope)
                expected = last_z+slope*(u[index]-last_u)
            ids = np.flatnonzero(slots == index)
            selected = _nearest_supported_layer(corrected[ids], expected, cfg)
            if selected is None:
                continue
            height, bin_roughness, layer_ids = selected
            original_ids = source_ids[ids[layer_ids]]
            out['profile_z'][index] = height
            out['profile_roughness'][index] = bin_roughness
            out['profile_support'][index] = len(layer_ids)
            out['profile_source_indices'][index] = original_ids.tolist()
            previous.append((float(u[index]), height))
    diagnostic.update(success=True, center_prior_error_m=float(plane[2]-expected_ground_z),
                      measured_profile_bins=int(np.isfinite(out['profile_z']).sum()),
                      central_source_indices=source_ids[central_ids].tolist())
    out['reason'] = 'trajectory_repaired_measured_profile_pending_surface_expansion'
    return out

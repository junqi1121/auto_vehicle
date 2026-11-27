"""Local cross-section road geometry, independent of image class decisions.

The caller supplies small SurfMap/CornerMap neighborhoods and owns scheduling,
resource guards, spatial indexing and output. This module never opens files,
uses a GPU, modifies input arrays, or treats a trajectory as a road label.
Positive lateral distance is left of the supplied forward direction.
"""

import math
from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class CurbConfig:
    station_spacing: float = 1.0
    longitudinal_half_window: float = 1.5
    lateral_bin: float = 0.20
    lateral_search: float = 18.0
    trajectory_to_ground: float = 2.05
    central_half_width: float = 0.75
    central_prior_band: float = 0.65
    min_central_points: int = 12
    central_fit_tolerance: float = 0.08
    max_central_roughness: float = 0.06
    profile_height_band: float = 0.85
    profile_mode_bin: float = 0.04
    min_profile_support: int = 5
    min_profile_mode_fraction: float = 0.20
    max_profile_roughness: float = 0.055
    min_side_distance: float = 0.60
    min_step_height: float = 0.06
    max_step_height: float = 0.30
    edge_transition_half_width: float = 0.10
    inner_fit_width: float = 0.80
    min_outer_platform_width: float = 0.60
    outer_fit_width: float = 0.90
    min_platform_bins: int = 3
    max_platform_roughness: float = 0.055
    max_platform_slope: float = 0.25
    max_road_cross_slope: float = 0.12
    corner_edge_tolerance: float = 0.30
    min_corner_points: int = 3
    min_corner_longitudinal_span: float = 0.40
    min_road_width: float = 3.0
    max_road_width: float = 20.0
    min_interior_coverage: float = 0.75
    max_interior_missing_width: float = 1.0
    max_interior_step: float = 0.08
    max_side_candidates: int = 8
    max_pair_candidates: int = 12
    candidate_separation: float = 0.40
    min_continuous_span: float = 5.0
    min_continuous_sections: int = 3
    max_regular_station_gap: float = 1.50
    max_regular_direction_deg: float = 30.0
    max_regular_lateral_change: float = 0.65
    max_gap_length: float = 3.0
    max_gap_direction_deg: float = 15.0
    max_gap_width_difference: float = 1.0
    max_gap_width_fraction: float = 0.20
    max_gap_elevation_error: float = 0.12

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(name + " must be a finite number")
            if name == "trajectory_to_ground":
                continue
            if value <= 0:
                raise ValueError(name + " must be positive")
        if self.min_step_height >= self.max_step_height:
            raise ValueError("min_step_height must be smaller than max_step_height")
        if self.min_road_width >= self.max_road_width:
            raise ValueError("min_road_width must be smaller than max_road_width")
        if self.outer_fit_width < self.min_outer_platform_width:
            raise ValueError("outer_fit_width must cover min_outer_platform_width")
        for name in ("min_profile_mode_fraction", "min_interior_coverage", "max_gap_width_fraction"):
            if getattr(self, name) > 1:
                raise ValueError(name + " must not exceed one")


def _config(config):
    return config if isinstance(config, CurbConfig) else CurbConfig(**({} if config is None else dict(config)))


def _xyz(points):
    points = np.asarray(points)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("Point neighborhoods must have shape N x >=3")
    points = np.asarray(points[:, :3], dtype=np.float64)
    return points[np.all(np.isfinite(points), axis=1)]


def _mad(values):
    if not len(values):
        return float("inf")
    center = np.median(values)
    return float(1.4826 * np.median(np.abs(values - center)))


def _lower_dense_mode(values, minimum, cfg):
    """Select a supported lower layer, never the single lowest return.

    Roof/body/vegetation returns can dominate a bin. A lower cluster is allowed
    only if it has both an absolute point count and a fraction of the dominant
    cluster; isolated low outliers therefore cannot define the road height.
    """
    values = np.asarray(values)
    if len(values) < minimum:
        return np.zeros(len(values), dtype=bool)
    origin = math.floor(float(values.min()) / cfg.profile_mode_bin) * cfg.profile_mode_bin
    bins = np.floor((values - origin) / cfg.profile_mode_bin).astype(np.int64)
    counts = np.bincount(bins)
    smooth = np.convolve(counts, np.ones(3, dtype=np.int64), mode="full")[1:-1]
    threshold = max(minimum, int(math.ceil(float(smooth.max()) * cfg.min_profile_mode_fraction)))
    peaks = np.flatnonzero(smooth >= threshold)
    if not len(peaks):
        return np.zeros(len(values), dtype=bool)
    # Pick a local count peak in the first supported cluster. This keeps the
    # lower layer but avoids choosing the sparse leading edge of that layer.
    first = int(peaks[0])
    end = first
    while end + 1 < len(smooth) and smooth[end + 1] >= threshold:
        end += 1
    mode = first + int(np.argmax(smooth[first:end + 1]))
    selected = np.abs(bins - mode) <= 1
    median = float(np.median(values[selected]))
    return selected & (np.abs(values - median) <= cfg.central_fit_tolerance)


def _fit_central(local, center_z, cfg):
    prior = center_z - cfg.trajectory_to_ground
    selected = ((np.abs(local[:, 1]) <= cfg.central_half_width) &
                (np.abs(local[:, 2] - prior) <= cfg.central_prior_band))
    values = local[selected]
    if len(values) < cfg.min_central_points:
        return None, "insufficient_central_surface"
    mode = _lower_dense_mode(values[:, 2] - prior, cfg.min_central_points, cfg)
    if mode.sum() < cfg.min_central_points:
        return None, "unsupported_central_height_layer"
    fit = mode
    coefficients = None
    for _ in range(4):
        fitted_values = values[fit]
        means = fitted_values.mean(axis=0)
        centered = fitted_values - means
        xx = float(np.mean(centered[:, 0] ** 2))
        yy = float(np.mean(centered[:, 1] ** 2))
        xy = float(np.mean(centered[:, 0] * centered[:, 1]))
        xz = float(np.mean(centered[:, 0] * centered[:, 2]))
        yz = float(np.mean(centered[:, 1] * centered[:, 2]))
        determinant = xx * yy - xy * xy
        if determinant <= max(1e-12, xx * yy * 1e-10):
            return None, "degenerate_central_surface"
        a = (xz * yy - yz * xy) / determinant
        b = (yz * xx - xz * xy) / determinant
        coefficients = np.array([a, b, means[2] - a * means[0] - b * means[1]])
        residual = values[:, 2] - (a * values[:, 0] + b * values[:, 1] + coefficients[2])
        next_fit = np.abs(residual) <= cfg.central_fit_tolerance
        if next_fit.sum() < cfg.min_central_points:
            return None, "insufficient_central_plane_inliers"
        fit = next_fit
    roughness = _mad(values[fit, 2] - (coefficients[0] * values[fit, 0] +
                                     coefficients[1] * values[fit, 1] + coefficients[2]))
    if roughness > cfg.max_central_roughness:
        return None, "rough_central_surface"
    if abs(float(coefficients[1])) > cfg.max_road_cross_slope:
        return None, "excessive_central_cross_slope"
    return {"plane": coefficients, "central_support": int(fit.sum()),
            "central_roughness": roughness}, "ok"


def _line_fit(u, z, support, cfg):
    if len(u) < cfg.min_platform_bins:
        return None
    span = float(u.max() - u.min() + cfg.lateral_bin)
    if span + 1e-7 < cfg.min_outer_platform_width:
        return None
    # Missing bins do not count toward the supported platform width.
    if len(u) * cfg.lateral_bin + 1e-7 < cfg.min_outer_platform_width:
        return None
    if np.max(np.diff(np.sort(u))) > 1.6 * cfg.lateral_bin:
        return None
    weights = np.minimum(support.astype(np.float64), 40.)
    mean_u, mean_z = np.average(u, weights=weights), np.average(z, weights=weights)
    centered_u = u - mean_u
    variance = float(np.sum(weights * centered_u * centered_u))
    if variance <= 1e-12:
        return None
    slope = float(np.sum(weights * centered_u * (z - mean_z))) / variance
    coef = np.array([slope, mean_z - slope * mean_u])
    residual = z - (slope * u + coef[1])
    roughness = float(np.sqrt(np.average(residual * residual, weights=weights)))
    return {"coef": coef, "roughness": roughness, "width": span,
            "support": int(support.sum()), "bins": int(len(u))}


def _side_candidates(record, local_corner, side, cfg):
    u, z = record["profile_u"], record["profile_z"]
    n, rough = record["profile_support"], record["profile_roughness"]
    good = np.isfinite(z) & np.isfinite(rough) & (n >= cfg.min_profile_support)
    good[good] &= rough[good] <= cfg.max_profile_roughness
    plane = record["plane"]
    vertical_scale = math.sqrt(1. + float(plane[0]) ** 2 + float(plane[1]) ** 2)
    candidates = []
    edges = np.arange(-cfg.lateral_search + cfg.lateral_bin,
                      cfg.lateral_search - cfg.lateral_bin / 2., cfg.lateral_bin)
    for edge in edges:
        if side * edge < cfg.min_side_distance:
            continue
        outward = side * (u - edge)
        inner = good & (outward <= -cfg.edge_transition_half_width + 1e-7) & (
            outward >= -cfg.inner_fit_width - 1e-7)
        inside = _line_fit(u[inner], z[inner], n[inner], cfg)
        if inside is None:
            continue
        if (inside["roughness"] > cfg.max_platform_roughness or
                abs(float(inside["coef"][0])) > cfg.max_road_cross_slope):
            continue
        inner_z = float(np.polyval(inside["coef"], edge))
        # A platform need only extend min_outer_platform_width from the curb.
        # Test nested contiguous prefixes, so a valid adjacent 0.6 m platform
        # is not discarded by a vehicle/vegetation return farther outside.
        # Build the order before masking good bins: missing/rough bins stop
        # the prefix and may never be skipped to reach a distant flat patch.
        outer_ids = np.flatnonzero(
            (outward >= cfg.edge_transition_half_width - 1e-7) &
            (outward <= cfg.outer_fit_width + 1e-7))
        outer_ids = outer_ids[np.argsort(outward[outer_ids])]
        if (not len(outer_ids) or
                outward[outer_ids[0]] > cfg.edge_transition_half_width + cfg.lateral_bin / 2. + 1e-7):
            continue
        outside = None
        for length, index in enumerate(outer_ids, 1):
            if not good[index]:
                break
            if length > 1 and outward[index] - outward[outer_ids[length - 2]] > 1.6 * cfg.lateral_bin:
                break
            prefix = outer_ids[:length]
            trial = _line_fit(u[prefix], z[prefix], n[prefix], cfg)
            if trial is None:
                continue  # Not yet the minimum supported width/bin count.
            trial_outer_z = float(np.polyval(trial["coef"], edge))
            trial_step = (trial_outer_z - inner_z) / vertical_scale
            if (trial["roughness"] > cfg.max_platform_roughness or
                    abs(float(trial["coef"][0])) > cfg.max_platform_slope or
                    not cfg.min_step_height <= trial_step <= cfg.max_step_height):
                break
            outside = trial
        if outside is None:
            continue
        outer_z = float(np.polyval(outside["coef"], edge))
        step = (outer_z - inner_z) / vertical_scale
        corner_z = local_corner[:, 2] - plane[0] * local_corner[:, 0]
        above_inner = corner_z - np.polyval(inside["coef"], local_corner[:, 1])
        corner_mask = ((np.abs(local_corner[:, 1] - edge) <= cfg.corner_edge_tolerance) &
                       (above_inner >= min(.035, step * .35)) &
                       (above_inner <= outer_z - inner_z + .08))
        count = int(corner_mask.sum())
        if count < cfg.min_corner_points:
            continue
        longitudinal = local_corner[corner_mask, 0]
        span = float(np.ptp(longitudinal))
        if span < cfg.min_corner_longitudinal_span:
            continue
        flatness = max(0., 1. - (inside["roughness"] + outside["roughness"]) /
                       (2. * cfg.max_platform_roughness))
        corner_score = min(1., count / 12.)
        support_score = min(1., min(inside["support"], outside["support"]) / 30.)
        span_score = min(1., span / (2. * cfg.longitudinal_half_window * .75))
        height_score = min(1., step / .12)
        score = (.30 * flatness + .25 * corner_score + .20 * support_score +
                 .15 * span_score + .10 * height_score)
        xyz = np.r_[record["center"][:2] + edge * record["lateral"], inner_z]
        candidates.append({"u": float(edge), "road_z": inner_z,
                           "outside_z": outer_z, "step_height": float(step),
                           "inner_slope": float(inside["coef"][0]),
                           "outer_slope": float(outside["coef"][0]),
                           "platform_width": float(outside["width"]),
                           "platform_roughness": float(outside["roughness"]),
                           "corner_count": count, "corner_span": span,
                           "point": xyz, "score": float(score)})
    candidates.sort(key=lambda item: item["score"], reverse=True)
    kept = []
    for candidate in candidates:
        if all(abs(candidate["u"] - old["u"]) >= cfg.candidate_separation - 1e-7
               for old in kept):
            kept.append(candidate)
        if len(kept) >= cfg.max_side_candidates:
            break
    return kept


def _longest_false_run(mask):
    longest = current = 0
    for value in mask:
        current = 0 if value else current + 1
        longest = max(longest, current)
    return longest


def _pair_candidates(record, cfg):
    pairs = []
    u, z = record["profile_u"], record["profile_z"]
    for left in record["left_candidates"]:
        for right in record["right_candidates"]:
            width = left["u"] - right["u"]
            if not cfg.min_road_width <= width <= cfg.max_road_width:
                continue
            interior = (u > right["u"] + .15) & (u < left["u"] - .15)
            good = np.isfinite(z[interior]) & (record["profile_support"][interior] >= cfg.min_profile_support)
            if not len(good) or float(good.mean()) < cfg.min_interior_coverage:
                continue
            if _longest_false_run(good) * cfg.lateral_bin > cfg.max_interior_missing_width + 1e-7:
                continue
            ui, zi = u[interior][good], z[interior][good]
            du, dz = np.diff(ui), np.abs(np.diff(zi))
            adjacent = du <= 1.6 * cfg.lateral_bin
            if np.any(dz[adjacent] > cfg.max_interior_step + cfg.max_road_cross_slope * du[adjacent]):
                continue
            # An equally convincing nearer curb is evidence against expanding
            # through its raised sidewalk toward an unrelated outer boundary.
            crossed_left = any(.25 < c["u"] < left["u"] - .5 and
                               c["score"] >= left["score"] - .08
                               for c in record["left_candidates"])
            crossed_right = any(right["u"] + .5 < c["u"] < -.25 and
                                c["score"] >= right["score"] - .08
                                for c in record["right_candidates"])
            if crossed_left or crossed_right:
                continue
            score = .45 * left["score"] + .45 * right["score"] + .10 * float(good.mean())
            pairs.append({"left": left, "right": right, "width": float(width),
                          "score": float(score), "interior_coverage": float(good.mean())})
    pairs.sort(key=lambda pair: pair["score"], reverse=True)
    return pairs[:cfg.max_pair_candidates]


def _assign_pair(record, pair):
    record["selected_pair"] = pair
    record["road_left"] = float(pair["left"]["u"])
    record["road_right"] = float(pair["right"]["u"])
    record["road_width"] = float(pair["width"])
    record["left_boundary_z"] = float(pair["left"]["road_z"])
    record["right_boundary_z"] = float(pair["right"]["road_z"])
    record["boundary_confidence"] = {"left": float(pair["left"]["score"]),
                                     "right": float(pair["right"]["score"])}
    record["confidence"] = float(pair["score"])


def analyze_section(surface, corner, center, forward, config=None):
    """Analyze one small map neighborhood and retain all geometric evidence.

    ``center.z`` is the reference sensor height; for a branch centered directly
    on its road surface use a config with ``trajectory_to_ground=0``. ``forward``
    is a two-dimensional map direction, and left is ``[-fy, fx]``.

    Returned ``plane=[a_s,b_u,c]`` predicts absolute map Z as ``a_s*s+b_u*u+c``.
    ``profile_z`` is absolute map Z at station s=0, with longitudinal slope
    removed. Interpolate it laterally, then add ``plane[0]*s`` for point labels.
    Missing profile bins contain NaN. A raw valid section must still pass
    ``refine_section_sequence`` before it becomes a confirmed road corridor.
    """
    cfg = _config(config)
    center = np.asarray(center, dtype=np.float64)
    forward = np.asarray(forward, dtype=np.float64)
    if center.shape != (3,) or forward.shape != (2,) or not np.isfinite(center).all() or not np.isfinite(forward).all():
        raise ValueError("center must be finite XYZ and forward must be finite XY")
    length = float(np.linalg.norm(forward))
    if length < 1e-8:
        raise ValueError("forward cannot be zero")
    forward = forward / length
    lateral = np.array([-forward[1], forward[0]])
    u = np.arange(-cfg.lateral_search + cfg.lateral_bin / 2., cfg.lateral_search, cfg.lateral_bin)
    record = {"center": center.copy(), "forward": forward, "lateral": lateral,
              "profile_u": u, "profile_z": np.full(len(u), np.nan),
              "profile_support": np.zeros(len(u), dtype=np.int32),
              "profile_roughness": np.full(len(u), np.nan),
              "plane": np.array([np.nan, np.nan, np.nan]),
              "ground_normal": np.full(3, np.nan), "central_support": 0,
              "central_roughness": float("nan"), "left_candidates": [],
              "right_candidates": [], "pair_candidates": [], "selected_pair": None,
              "road_left": float("nan"), "road_right": float("nan"),
              "road_width": float("nan"), "left_boundary_z": float("nan"),
              "right_boundary_z": float("nan"), "left_valid": False,
              "right_valid": False, "boundary_confidence": {"left": 0., "right": 0.},
              "confidence": 0., "valid": False, "geometric_valid": False,
              "sequence_supported": False, "observed": True,
              "interpolated": False, "reason": "unprocessed"}
    neighborhoods = []
    for points in (surface, corner):
        xyz = _xyz(points)
        dx, dy = xyz[:, 0] - center[0], xyz[:, 1] - center[1]
        st = np.column_stack((dx * forward[0] + dy * forward[1],
                              dx * lateral[0] + dy * lateral[1]))
        keep = (np.abs(st[:, 0]) <= cfg.longitudinal_half_window) & (np.abs(st[:, 1]) < cfg.lateral_search)
        neighborhoods.append(np.column_stack((st[keep], xyz[keep, 2])))
    local, local_corner = neighborhoods
    fitted, reason = _fit_central(local, center[2], cfg)
    if fitted is None:
        record["reason"] = reason
        return record
    record.update(fitted)
    plane = record["plane"]
    horizontal_gradient = plane[0] * forward + plane[1] * lateral
    normal = np.r_[-horizontal_gradient, 1.]
    record["ground_normal"] = normal / np.linalg.norm(normal)
    longitudinal_corrected = local[:, 2] - plane[0] * local[:, 0]
    residual = longitudinal_corrected - (plane[1] * local[:, 1] + plane[2])
    plausible = np.abs(residual) <= cfg.profile_height_band
    slots = np.floor((local[:, 1] + cfg.lateral_search) / cfg.lateral_bin).astype(np.int64)
    for index in np.unique(slots[plausible]):
        values = longitudinal_corrected[plausible & (slots == index)]
        selected = _lower_dense_mode(values, cfg.min_profile_support, cfg)
        if selected.sum() < cfg.min_profile_support:
            continue
        height = float(np.median(values[selected]))
        roughness = _mad(values[selected] - height)
        if roughness <= cfg.max_profile_roughness:
            record["profile_z"][index] = height
            record["profile_support"][index] = int(selected.sum())
            record["profile_roughness"][index] = roughness
    record["left_candidates"] = _side_candidates(record, local_corner, 1., cfg)
    record["right_candidates"] = _side_candidates(record, local_corner, -1., cfg)
    for name in ("left", "right"):
        candidates = record[name + "_candidates"]
        if candidates:
            record[name + "_valid"] = True
            record["road_" + name] = float(candidates[0]["u"])
            record[name + "_boundary_z"] = float(candidates[0]["road_z"])
            record["boundary_confidence"][name] = float(candidates[0]["score"])
    record["pair_candidates"] = _pair_candidates(record, cfg)
    if record["pair_candidates"]:
        _assign_pair(record, record["pair_candidates"][0])
        record.update(valid=True, geometric_valid=True, reason="bilateral_geometry_pending_longitudinal_support")
    elif not record["left_valid"] and not record["right_valid"]:
        record["reason"] = "no_supported_raised_curbs"
    elif not record["left_valid"] or not record["right_valid"]:
        record["reason"] = "single_supported_curb"
    else:
        record["reason"] = "incompatible_curb_pair_or_discontinuous_interior"
    return record


def _angle(first, second):
    a, b = first["forward"], second["forward"]
    return math.degrees(math.acos(float(np.clip(a[0] * b[0] + a[1] * b[1], -1., 1.))))


def _surface_height(record, xy):
    delta = np.asarray(xy) - record["center"][:2]
    s = delta[0] * record["forward"][0] + delta[1] * record["forward"][1]
    lateral = delta[0] * record["lateral"][0] + delta[1] * record["lateral"][1]
    u, z = record["profile_u"], record["profile_z"]
    if not len(u):
        return float("nan")
    right = int(np.searchsorted(u, lateral))
    if right < len(u) and abs(float(u[right] - lateral)) <= 1e-7:
        return float(z[right] + record["plane"][0] * s)
    if right == 0 or right == len(u) or not np.isfinite(z[right - 1:right + 1]).all():
        return float("nan")
    fraction = (lateral - u[right - 1]) / (u[right] - u[right - 1])
    return float((1. - fraction) * z[right - 1] + fraction * z[right] + record["plane"][0] * s)


def _compatible(first, second, cfg, gap=False):
    """Compare physical boundaries, not raw lateral offsets of different frames."""
    if first.get("chain_id", 0) != second.get("chain_id", 0):
        return False, float("inf")
    direction_limit = cfg.max_gap_direction_deg if gap else cfg.max_regular_direction_deg
    if _angle(first, second) > direction_limit + 1e-7:
        return False, float("inf")
    w1, w2 = first["road_width"], second["road_width"]
    width_change = abs(w1 - w2)
    if gap:
        if width_change > cfg.max_gap_width_difference or width_change > cfg.max_gap_width_fraction * min(w1, w2):
            return False, float("inf")
    elif width_change > max(cfg.max_gap_width_difference, cfg.max_gap_width_fraction * min(w1, w2)):
        return False, float("inf")
    heading = first["forward"] + second["forward"]
    heading /= np.linalg.norm(heading)
    lateral = np.array([-heading[1], heading[0]])
    side_changes = []
    for name in ("left", "right"):
        a = first["center"][:2] + first["road_" + name] * first["lateral"]
        b = second["center"][:2] + second["road_" + name] * second["lateral"]
        difference = b - a
        side_changes.append(abs(float(difference[0] * lateral[0] + difference[1] * lateral[1])))
    distance = float(np.linalg.norm(second["center"][:2] - first["center"][:2]))
    lateral_limit = cfg.max_regular_lateral_change + (.10 * distance if gap else 0.)
    if max(side_changes) > lateral_limit:
        return False, float("inf")
    expected = _surface_height(first, second["center"][:2])
    actual = _surface_height(second, second["center"][:2])
    expected_back = _surface_height(second, first["center"][:2])
    actual_back = _surface_height(first, first["center"][:2])
    errors = [abs(expected - actual), abs(expected_back - actual_back)]
    if not np.isfinite(errors).all() or max(errors) > cfg.max_gap_elevation_error:
        return False, float("inf")
    return True, .25 * width_change + .25 * max(side_changes) + max(errors)


def _select_continuous_pairs(records, indices, cfg):
    """Small dynamic program over each raw geometrically valid run."""
    if not indices:
        return
    costs, previous = [], []
    for offset, index in enumerate(indices):
        choices = records[index]["pair_candidates"]
        score = np.array([choice["score"] for choice in choices])
        predecessor = np.full(len(choices), -1, dtype=np.int32)
        if offset:
            values = np.full(len(choices), -np.inf)
            for j, pair in enumerate(choices):
                second = dict(records[index]); _assign_pair(second, pair)
                for k, old_pair in enumerate(records[indices[offset - 1]]["pair_candidates"]):
                    first = dict(records[indices[offset - 1]]); _assign_pair(first, old_pair)
                    allowed, penalty = _compatible(first, second, cfg)
                    if allowed and costs[-1][k] + score[j] - penalty > values[j]:
                        values[j] = costs[-1][k] + score[j] - penalty
                        predecessor[j] = k
            # A physical discontinuity starts a new path rather than coercing
            # a low-scoring pair to connect two unrelated curb chains.
            restart = predecessor < 0
            values[restart] = score[restart]
            score = values
        costs.append(score)
        previous.append(predecessor)
    choice = int(np.argmax(costs[-1]))
    for offset in range(len(indices) - 1, -1, -1):
        _assign_pair(records[indices[offset]], records[indices[offset]]["pair_candidates"][choice])
        old = int(previous[offset][choice])
        if offset:
            choice = old if old >= 0 else int(np.argmax(costs[offset - 1]))


def _confirm_run(records, indices, cfg):
    if not indices:
        return
    distances = np.array([records[i]["s"] for i in indices], dtype=np.float64)
    span = float(distances[-1] - distances[0])
    independent = 0
    last = -float("inf")
    # Two station windows only count as independent if their longitudinal
    # footprints do not overlap. Six nearby overlapping views are not six
    # independent observations of a curb.
    for value in distances:
        if value - last >= 2. * cfg.longitudinal_half_window - 1e-6:
            independent += 1
            last = float(value)
    supported = (span >= cfg.min_continuous_span - 1e-7 and
                 len(indices) >= cfg.min_continuous_sections and independent >= 2)
    for index in indices:
        records[index]["sequence_supported"] = bool(supported)
        records[index]["valid"] = bool(supported)
        records[index]["longitudinal_support_span"] = span
        records[index]["independent_support_windows"] = independent
        records[index]["reason"] = "confirmed_bilateral_curbs" if supported else "insufficient_independent_longitudinal_support"


def _interpolate_gap(record, first, second, fraction, cfg):
    out = dict(record)
    bounds = {}
    for name in ("left", "right"):
        start = first["center"][:2] + first["road_" + name] * first["lateral"]
        end = second["center"][:2] + second["road_" + name] * second["lateral"]
        point = (1. - fraction) * start + fraction * end
        difference = point - record["center"][:2]
        bounds[name] = float(difference[0] * record["lateral"][0] + difference[1] * record["lateral"][1])
    if bounds["right"] >= 0 or bounds["left"] <= 0:
        return None
    width = bounds["left"] - bounds["right"]
    if not cfg.min_road_width <= width <= cfg.max_road_width:
        return None
    for name in ("left", "right"):
        for candidate in record.get(name + "_candidates", ()):
            if bounds["right"] + .30 < candidate["u"] < bounds["left"] - .30:
                return None
    predicted = np.full(len(record["profile_u"]), np.nan)
    for j, u in enumerate(record["profile_u"]):
        xy = record["center"][:2] + u * record["lateral"]
        a, b = _surface_height(first, xy), _surface_height(second, xy)
        if np.isfinite(a) and np.isfinite(b):
            predicted[j] = (1. - fraction) * a + fraction * b
    interior = (record["profile_u"] >= bounds["right"]) & (record["profile_u"] <= bounds["left"])
    if not interior.any() or np.isfinite(predicted[interior]).mean() < cfg.min_interior_coverage:
        return None
    observed = np.isfinite(record["profile_z"]) & interior & np.isfinite(predicted)
    # Existing surface evidence can veto a geometric bridge. The predicted
    # corridor never overwrites an observed raised platform or a changed level.
    if observed.any() and np.percentile(np.abs(record["profile_z"][observed] - predicted[observed]), 80) > cfg.max_gap_elevation_error:
        return None
    contradictory = np.zeros(len(interior), dtype=bool)
    contradictory[observed] = np.abs(record["profile_z"][observed] - predicted[observed]) >= cfg.min_step_height
    if _longest_false_run(~contradictory) * cfg.lateral_bin >= .40 - 1e-7:
        return None
    profile = record["profile_z"].copy()
    fill = ~np.isfinite(profile) & np.isfinite(predicted) & interior
    profile[fill] = predicted[fill]
    out["profile_z"] = profile
    out["profile_interpolated"] = fill
    if not np.isfinite(out["plane"]).all():
        out["plane"] = (1. - fraction) * first["plane"] + fraction * second["plane"]
        out["plane"][2] = float(np.interp(0., record["profile_u"][np.isfinite(predicted)], predicted[np.isfinite(predicted)]))
    out.update(road_left=bounds["left"], road_right=bounds["right"], road_width=width,
               valid=True, sequence_supported=True, observed=False, interpolated=True,
               reason="short_gap_between_consistent_confirmed_curbs",
               confidence=min(first["confidence"], second["confidence"]) * .80,
               interpolation_endpoints=[first.get("index"), second.get("index")])
    out["boundary_confidence"] = {name: min(first["boundary_confidence"][name],
                                            second["boundary_confidence"][name]) * .80
                                  for name in ("left", "right")}
    for name in ("left", "right"):
        out[name + "_boundary_z"] = _surface_height(out, out["center"][:2] + bounds[name] * out["lateral"])
    return out


def refine_section_sequence(records, config=None):
    """Confirm sustained paired curbs and bridge only strictly bounded gaps.

    Returns new record dictionaries, retaining caller metadata such as index,
    pose_index, chain_id and station arc length s. ``left_valid/right_valid``
    remain the original per-side detection results, including for interpolated
    sections. ``valid`` is the final usable-corridor decision.

    Explicitly excluded records (``excluded=True`` or an exclusion reason) are
    never confirmed or bridged. The caller owns polygon-to-station exclusion
    and must also apply the polygons to individual output points.
    """
    cfg = _config(config)
    result = [dict(record) for record in records]
    previous = None
    running = 0.
    for index, record in enumerate(result):
        record.setdefault("index", index)
        record.setdefault("chain_id", 0)
        if previous is None or previous["chain_id"] != record["chain_id"]:
            running = 0.
        else:
            running += float(np.linalg.norm(record["center"][:2] - previous["center"][:2]))
        record.setdefault("s", running)
        running = float(record["s"])
        record.setdefault("geometric_valid", bool(record.get("valid", False)))
        record["valid"] = False
        record["sequence_supported"] = False
        record["interpolated"] = False
        record["observed"] = True
        previous = record
    def excluded(record):
        return bool(record.get("excluded", False)) or "exclusion" in str(record.get("reason", "")) or str(record.get("reason", "")).startswith("excluded")
    # Optimize pair choices separately in each raw run; absent/invalid stations
    # deliberately break this stage and can only be filled after confirmation.
    runs, run = [], []
    for i, record in enumerate(result):
        eligible = record["geometric_valid"] and bool(record.get("pair_candidates")) and not excluded(record)
        if run and (not eligible or record["chain_id"] != result[run[-1]]["chain_id"] or
                    not 0 < record["s"] - result[run[-1]]["s"] <= cfg.max_regular_station_gap):
            runs.append(run); run = []
        if eligible:
            run.append(i)
    if run:
        runs.append(run)
    for indices in runs:
        _select_continuous_pairs(result, indices, cfg)
        continuous = []
        for index in indices:
            if continuous and not _compatible(result[continuous[-1]], result[index], cfg)[0]:
                _confirm_run(result, continuous, cfg)
                continuous = []
            continuous.append(index)
        _confirm_run(result, continuous, cfg)
    # Gap length counts missing station footprints, e.g. three missing 1 m
    # stations form a 3 m gap even though endpoint centers are 4 m apart.
    i = 0
    while i < len(result):
        if result[i]["valid"]:
            i += 1
            continue
        start = i
        while i < len(result) and not result[i]["valid"]:
            i += 1
        end = i
        if start == 0 or end == len(result):
            continue
        first, second = result[start - 1], result[end]
        gap_records = result[start:end]
        if any(excluded(record) or record["chain_id"] != first["chain_id"] for record in gap_records):
            continue
        separation = float(second["s"] - first["s"])
        missing_length = max(len(gap_records) * cfg.station_spacing,
                             separation - cfg.station_spacing)
        if separation <= 0 or missing_length > cfg.max_gap_length + 1e-7:
            continue
        if not _compatible(first, second, cfg, gap=True)[0]:
            continue
        replacements = []
        for record in gap_records:
            fraction = float((record["s"] - first["s"]) / separation)
            if not 0 < fraction < 1:
                replacements = []
                break
            replacement = _interpolate_gap(record, first, second, fraction, cfg)
            if replacement is None:
                replacements = []
                break
            replacements.append(replacement)
        if len(replacements) == len(gap_records):
            result[start:end] = replacements
    return result

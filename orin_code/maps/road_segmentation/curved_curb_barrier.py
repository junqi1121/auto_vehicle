"""Finite curved-curb projection for bounded point batches.

The caller owns scene selection, surface evidence, classification and resource
checkpoints. Vertices must be ordered so that the raised/nonroad side is on the
RIGHT when walking the curve; for the reviewed island this means north to south
to west. Positive signed distance is right/nonroad, negative is left/road.
This module does not infer that every point on either side has the same label.
"""

from workspace_runtime import activate

activate()
import numpy as np


def _xy_array(value, name, minimum_rows):
    array = np.asarray(value, dtype=np.float64)
    if array.ndim != 2 or array.shape[1] != 2 or len(array) < minimum_rows:
        raise ValueError("%s must have shape (N, 2), N >= %d" %
                         (name, minimum_rows))
    if not np.all(np.isfinite(array)):
        raise ValueError("%s must contain only finite coordinates" % name)
    return array


def _vertex_attribute(value, count, name, scalar_allowed=False):
    array = np.asarray(value, dtype=np.float64)
    if scalar_allowed and array.ndim == 0:
        array = np.full(count, float(array), dtype=np.float64)
    if array.shape != (count,) or not np.all(np.isfinite(array)):
        raise ValueError("%s must contain one finite value per vertex%s" %
                         (name, " or a finite scalar" if scalar_allowed else ""))
    return array


def project_curved_curb(points_xy, vertices_xy, z_road=None,
                        across_slope=None, endpoint_tolerance=0.0):
    """Project XY onto the nearest FINITE segment of an oriented polyline.

    Inputs are metres. ``z_road`` is the road-side floor height at each curb
    vertex, not the curb top. ``across_slope`` (scalar or per vertex) is dz/dm
    towards the curve's RIGHT. Its default is zero. The floor is locally
    extended with along and across slopes, but only caller-selected, in-range
    points should be classified with that extrapolation.

    The returned dict contains arrays of length N (XY arrays have shape N, 2):
    * projected_xy, tangent: closest finite point and unit segment tangent;
    * segment_index, segment_t, raw_segment_t: selected segment and projection
      fractions, clamped to [0, 1] or unclamped respectively;
    * arclength: distance along the polyline to the finite projection;
    * distance, signed_distance: Euclidean distance and oriented distance;
    * signed_lateral: displacement along the right unit normal;
    * along_offset: displacement along the selected segment tangent;
    * in_range: false beyond either global endpoint's perpendicular cap.
      ``endpoint_tolerance`` permits that much extension in metres, default 0;
    * if z_road is supplied: road_z, along_slope and across_slope, where road_z
      includes the tangent and right-normal offsets from the finite projection.

    At an exactly tangent endpoint extension signed_distance is zero because
    no road/nonroad side can be assigned; in_range is false by default there.
    Equidistant segments deterministically prefer the earlier segment. This
    local sign is not a polygon containment test, especially at sharp corners.
    Degenerate segments and nonfinite data are rejected. Empty point batches
    are supported. Memory is O(N + vertices), not O(N * segments); callers must
    bound N and checkpoint between batches.
    """
    points = _xy_array(points_xy, "points_xy", 0)
    vertices = _xy_array(vertices_xy, "vertices_xy", 2)
    tolerance = np.asarray(endpoint_tolerance, dtype=np.float64)
    if tolerance.ndim != 0 or not np.isfinite(tolerance) or tolerance < 0:
        raise ValueError("endpoint_tolerance must be a finite nonnegative scalar")
    tolerance = float(tolerance)
    segment_vector = np.diff(vertices, axis=0)
    segment_length = np.sqrt(np.einsum("ij,ij->i", segment_vector, segment_vector))
    if not np.all(np.isfinite(segment_length)) or np.any(segment_length <= 1e-10):
        raise ValueError("vertices_xy contains a degenerate segment")
    unit = segment_vector / segment_length[:, None]
    cumulative = np.concatenate(([0.0], np.cumsum(segment_length)))
    heights = None if z_road is None else _vertex_attribute(
        z_road, len(vertices), "z_road")
    cross = _vertex_attribute(0.0 if across_slope is None else across_slope,
                              len(vertices), "across_slope", scalar_allowed=True)
    if heights is None and across_slope is not None:
        raise ValueError("across_slope requires z_road")

    count = len(points)
    best_squared = np.full(count, np.inf)
    best_segment = np.zeros(count, dtype=np.int64)
    best_raw = np.zeros(count, dtype=np.float64)
    best_t = np.zeros(count, dtype=np.float64)
    for index, (start, direction, length) in enumerate(zip(
            vertices[:-1], unit, segment_length)):
        displacement = points - start
        raw = np.einsum("ij,j->i", displacement, direction) / length
        clamped = np.clip(raw, 0.0, 1.0)
        delta = displacement - (clamped * length)[:, None] * direction
        squared = np.einsum("ij,ij->i", delta, delta)
        take = squared < best_squared
        best_squared[take] = squared[take]
        best_segment[take] = index
        best_raw[take] = raw[take]
        best_t[take] = clamped[take]

    tangent = unit[best_segment]
    projected = vertices[best_segment] + (
        best_t * segment_length[best_segment])[:, None] * tangent
    delta = points - projected
    along_offset = np.einsum("ij,ij->i", delta, tangent)
    lateral = delta[:, 0] * tangent[:, 1] - delta[:, 1] * tangent[:, 0]
    distance = np.sqrt(best_squared)
    in_range = np.ones(count, dtype=bool)
    # Use the raw projection fraction, not numerical along_offset residue at
    # an interior projection. The tiny metric slack covers roundoff at caps.
    cap_slack = 1e-10
    in_range &= ~((best_segment == 0) &
                  (best_raw * segment_length[0] < -tolerance - cap_slack))
    in_range &= ~((best_segment == len(segment_length) - 1) &
                 ((best_raw - 1.0) * segment_length[-1] > tolerance + cap_slack))
    result = {
        "projected_xy": projected,
        "tangent": tangent,
        "segment_index": best_segment,
        "segment_t": best_t,
        "raw_segment_t": best_raw,
        "arclength": cumulative[best_segment] + best_t * segment_length[best_segment],
        "distance": distance,
        "signed_distance": distance * np.sign(lateral),
        "signed_lateral": lateral,
        "along_offset": along_offset,
        "in_range": in_range,
    }
    if heights is not None:
        next_segment = best_segment + 1
        interpolated_z = heights[best_segment] * (1.0 - best_t) + heights[next_segment] * best_t
        along_slope = (heights[next_segment] - heights[best_segment]) / segment_length[best_segment]
        cross_slope = cross[best_segment] * (1.0 - best_t) + cross[next_segment] * best_t
        result.update(road_z=interpolated_z + along_slope * along_offset + cross_slope * lateral,
                      along_slope=along_slope, across_slope=cross_slope)
    return result

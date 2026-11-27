"""Spatially smooth a front-link pose trajectory without changing its timing.

The vehicle's heading is tied to the tangent at base_link, which lies behind
front_link.  This is a forward, approximately no-slip path model, not a speed
planner or an assertion that base_link is exactly the physical rear axle.
Only NumPy and SciPy are needed; all functions leave their inputs untouched.
"""

import numpy as np
from scipy.interpolate import UnivariateSpline
from scipy.spatial.transform import Rotation


def geometry_metrics(positions):
    """Use the same polygonal curvature estimator for either input or output."""
    xy = np.asarray(positions, dtype=float)[:, :2]
    segments = np.diff(xy, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    if np.any(lengths <= 1e-9):
        raise ValueError("path contains a zero-length XY segment")
    turning = np.arctan2(
        segments[:-1, 0] * segments[1:, 1]
        - segments[:-1, 1] * segments[1:, 0],
        np.sum(segments[:-1] * segments[1:], axis=1))
    curvature = turning / (0.5 * (lengths[:-1] + lengths[1:]))
    stations = np.r_[0.0, np.cumsum(lengths)]
    change = np.diff(curvature)
    curvature_rate = change / np.diff(stations[1:-1])
    return {
        "xy_length_m": float(stations[-1]),
        "xy_segment_min_m": float(lengths.min()),
        "xy_segment_mean_m": float(lengths.mean()),
        "xy_segment_max_m": float(lengths.max()),
        "absolute_curvature_p95_per_m": float(np.percentile(abs(curvature), 95)),
        "absolute_curvature_max_per_m": float(np.max(abs(curvature))),
        "curvature_change_rms_per_m": float(np.sqrt(np.mean(change ** 2))),
        "curvature_rate_rms_per_m2": float(np.sqrt(np.mean(curvature_rate ** 2))),
    }


class _EndpointSpline:
    """Cubic smoothing spline with compact C2 endpoint value/slope corrections."""

    def __init__(self, stations, values, residual_rms, endpoint_slopes=None):
        self.spline = UnivariateSpline(
            stations, values, s=len(stations) * residual_rms ** 2, k=3)
        self.ends = (float(stations[0]), float(stations[-1]))
        self.width = min(12.0, (self.ends[1] - self.ends[0]) / 3.0)
        self.corrections = []
        for index, sign in ((0, 1.0), (-1, -1.0)):
            station = float(stations[index])
            value_delta = float(values[index] - self.spline(station))
            slope_delta = (0.0 if endpoint_slopes is None else
                           float(endpoint_slopes[index] - self.spline(station, 1)))
            self.corrections.append((station, sign, value_delta, slope_delta))

    def __call__(self, stations, derivative=0):
        x = np.asarray(stations, dtype=float)
        result = self.spline(x, derivative)
        for end, sign, delta, slope_delta in self.corrections:
            u = np.clip(sign * (x - end) / self.width, 0.0, 1.0)
            if derivative == 0:
                h = 1 - 10 * u ** 3 + 15 * u ** 4 - 6 * u ** 5
                g = u - 6 * u ** 3 + 8 * u ** 4 - 3 * u ** 5
                result = result + delta * h + sign * self.width * slope_delta * g
            elif derivative == 1:
                dh = -30 * u ** 2 + 60 * u ** 3 - 30 * u ** 4
                dg = 1 - 18 * u ** 2 + 32 * u ** 3 - 15 * u ** 4
                result = result + sign / self.width * delta * dh + slope_delta * dg
            elif derivative == 2:
                ddh = -60 * u + 180 * u ** 2 - 120 * u ** 3
                ddg = -36 * u + 96 * u ** 2 - 60 * u ** 3
                result = (result + delta / self.width ** 2 * ddh
                          + sign / self.width * slope_delta * ddg)
            else:
                raise ValueError("only derivatives 0, 1 and 2 are supported")
        return result


def _continuous_quaternions(quaternions):
    output = np.array(quaternions, copy=True)
    for i in range(1, len(output)):
        if np.dot(output[i - 1], output[i]) < 0:
            output[i] *= -1
    return output


def _curvature(velocity, acceleration):
    speed = np.linalg.norm(velocity[:, :2], axis=1)
    if np.any(speed <= 1e-6):
        raise ValueError("smoothed path has an undefined heading or cusp")
    return ((velocity[:, 0] * acceleration[:, 1]
             - velocity[:, 1] * acceleration[:, 0]) / speed ** 3)


def smooth_trajectory(rows, max_deviation=0.5, wheelbase=2.9):
    """Return (poses, JSON-friendly summary, diagnostic NumPy arrays).

    ``rows`` uses timestamp,x,y,z,qx,qy,qz,qw. Output retains its row count,
    timestamp correspondence and endpoint poses. ``wheelbase`` is the known
    front_link-to-base_link X offset, not a measured steering-wheelbase claim.
    ``max_deviation`` bounds XY displacement at every exported sample.

    Prefer an XY smoothing residual of 0.06 m per axis, then progressively
    reduce that budget until the geometric model fits the displacement bound.
    A bound incompatible with heading/tangent consistency raises ValueError.
    """
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != 8 or len(data) < 4:
        raise ValueError("expected at least four timestamp/XYZ/quaternion rows")
    if not np.isfinite(data).all():
        raise ValueError("trajectory must contain only finite values")
    if not np.isfinite(max_deviation) or max_deviation <= 0:
        raise ValueError("max_deviation must be positive and finite")
    if not np.isfinite(wheelbase) or wheelbase <= 0:
        raise ValueError("front-to-base offset must be positive and finite")
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("trajectory timestamps must be strictly increasing")
    norms = np.linalg.norm(data[:, 4:], axis=1)
    if np.any(abs(norms - 1) > 5e-5):
        raise ValueError("trajectory quaternions must be unit length")
    original_rotation = Rotation.from_quat(data[:, 4:])
    original_rpy = original_rotation.as_euler("xyz")
    original_rpy[:, 2] = np.unwrap(original_rpy[:, 2])
    if np.any(abs(original_rpy[:, 1]) >= np.deg2rad(80)):
        raise ValueError("near-vertical poses are unsupported by the vehicle path model")
    original_rear = data[:, 1:4] - original_rotation.apply([wheelbase, 0.0, 0.0])
    segments = np.linalg.norm(np.diff(original_rear[:, :2], axis=0), axis=1)
    if np.any(segments <= 1e-8):
        raise ValueError("base path contains zero or degenerate XY arc intervals")
    source_s = np.r_[0.0, np.cumsum(segments)]

    # Keep grades and body tilt while suppressing small recording noise.
    z_fit = _EndpointSpline(source_s, original_rear[:, 2], 0.025)
    tilt_fits = [_EndpointSpline(source_s, original_rpy[:, axis], np.deg2rad(0.15))
                 for axis in (0, 1)]
    attempts = []
    chosen = None
    for residual in (0.06, 0.05, 0.04, 0.03, 0.02, 0.01, 0.0):
        fits = [_EndpointSpline(source_s, original_rear[:, axis], residual)
                for axis in (0, 1)]
        endpoint_d = np.column_stack([fit(source_s[[0, -1]], 1) for fit in fits])
        endpoint_speed = np.linalg.norm(endpoint_d, axis=1)
        endpoint_yaw = original_rpy[[0, -1], 2]
        desired = endpoint_speed[:, None] * np.column_stack(
            (np.cos(endpoint_yaw), np.sin(endpoint_yaw)))
        fits = [_EndpointSpline(source_s, original_rear[:, axis], residual,
                                endpoint_slopes=desired[:, axis]) for axis in (0, 1)]

        def evaluate(stations):
            rear = np.column_stack((fits[0](stations), fits[1](stations), z_fit(stations)))
            velocity = np.column_stack((fits[0](stations, 1), fits[1](stations, 1)))
            if np.any(np.linalg.norm(velocity, axis=1) <= 1e-6):
                raise ValueError("smoothed path has an undefined heading or cusp")
            yaw = np.unwrap(np.arctan2(velocity[:, 1], velocity[:, 0]))
            yaw += 2 * np.pi * round((original_rpy[0, 2] - yaw[0]) / (2 * np.pi))
            rpy = np.column_stack((tilt_fits[0](stations), tilt_fits[1](stations), yaw))
            rotation = Rotation.from_euler("xyz", rpy)
            front = rear + rotation.apply([wheelbase, 0.0, 0.0])
            return rear, rpy, rotation, front

        rear, rpy, rotation, front = evaluate(source_s)
        # Set exact endpoint values, avoiding roundoff in frame reconstruction.
        front[[0, -1]] = data[[0, -1], 1:4]
        displacement = np.linalg.norm(front[:, :2] - data[:, 1:3], axis=1)
        actual_max = float(displacement.max())
        attempts.append({"xy_residual_rms_m": residual,
                         "maximum_xy_displacement_m": actual_max})
        if actual_max <= max_deviation + 1e-10:
            chosen = (residual, rear, rpy, rotation, front, displacement)
            break
    if chosen is None:
        smallest = min(item["maximum_xy_displacement_m"] for item in attempts)
        raise ValueError("cannot satisfy {:.6g} m XY bound with the forward vehicle "
                         "model; best candidate requires {:.6g} m".format(
                             max_deviation, smallest))
    residual, rear, rpy, rotation, front, displacement = chosen
    result = data.copy()
    result[:, 1:4] = front
    quaternions = rotation.as_quat()
    quaternions[[0, -1]] = original_rotation[[0, -1]].as_quat()
    result[:, 4:] = _continuous_quaternions(quaternions)

    dense_s = np.linspace(0.0, source_s[-1], max(201, int(np.ceil(source_s[-1] / 0.2)) + 1))
    dense_rear, dense_rpy, _, dense_front = evaluate(dense_s)
    dense_velocity = np.column_stack([fit(dense_s, 1) for fit in fits])
    dense_acceleration = np.column_stack([fit(dense_s, 2) for fit in fits])
    rear_curvature = _curvature(dense_velocity, dense_acceleration)
    front_velocity = np.gradient(dense_front, dense_s, axis=0, edge_order=2)
    front_acceleration = np.gradient(front_velocity, dense_s, axis=0, edge_order=2)
    front_curvature = _curvature(front_velocity, front_acceleration)
    angular_delta = np.linalg.norm(
        (original_rotation.inv() * Rotation.from_quat(result[:, 4:])).as_rotvec(), axis=1)
    summary = {
        "method": "base-link cubic smoothing spline; tangent heading; C2 endpoint constraints",
        "pose_count": int(len(result)),
        "front_to_base_x_offset_m": float(wheelbase),
        "maximum_allowed_xy_displacement_m": float(max_deviation),
        "selected_xy_residual_rms_m_per_axis": float(residual),
        "z_residual_rms_m": 0.025,
        "roll_pitch_residual_rms_deg": 0.15,
        "endpoint_correction_extent_m": float(fits[0].width),
        "maximum_xy_displacement_m": float(displacement.max()),
        "p95_xy_displacement_m": float(np.percentile(displacement, 95)),
        "rms_xy_displacement_m": float(np.sqrt(np.mean(displacement ** 2))),
        "maximum_z_displacement_m": float(np.max(abs(front[:, 2] - data[:, 3]))),
        "maximum_orientation_change_deg": float(np.rad2deg(angular_delta.max())),
        "endpoint_position_error_m": float(np.max(abs(result[[0, -1], 1:4] - data[[0, -1], 1:4]))),
        "endpoint_orientation_error_rad": float(angular_delta[[0, -1]].max()),
        "timestamps_preserved": bool(np.array_equal(result[:, 0], data[:, 0])),
        "before": geometry_metrics(data[:, 1:4]),
        "after": geometry_metrics(result[:, 1:4]),
        "dense_base_curvature_max_per_m": float(np.max(abs(rear_curvature))),
        "dense_base_min_turning_radius_m": float(1.0 / max(np.max(abs(rear_curvature)), 1e-15)),
        "candidates": attempts,
        "assumptions": ["Forward motion, approximately no lateral slip at base_link",
                        "Spatial smoothing only; original recording timestamps retained",
                        "XY deviation bound applies to exported samples, not road clearance"],
    }
    diagnostics = {
        "source_s": source_s,
        "original_rear": original_rear,
        "smooth_rear": rear,
        "original_rpy": original_rpy,
        "smooth_rpy": rpy,
        "xy_displacement": displacement,
        "dense_s": dense_s,
        "dense_rear": dense_rear,
        "dense_front": dense_front,
        "dense_yaw": dense_rpy[:, 2],
        "dense_rear_curvature": rear_curvature,
        "dense_front_curvature": front_curvature,
    }
    return result, summary, diagnostics

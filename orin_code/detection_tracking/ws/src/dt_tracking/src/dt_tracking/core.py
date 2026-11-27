"""ROS z-up/time-aware adaptation of the AB3DMOT tracking algorithm.

Original AB3DMOT: Xinshuo Weng and coauthors, Carnegie Mellon University.
Reference commit: 61f3bd72574093e367916c757b4747ca445f978c.
Use is subject to licenses/AB3DMOT-LICENSE.txt; see PROVENANCE.md for changes.
This module deliberately has no ROS, dataset, visualization, GPU or JIT imports.
"""

from dataclasses import dataclass
import math

import numpy as np
from filterpy.kalman import KalmanFilter
from scipy.optimize import linear_sum_assignment
from scipy.spatial import ConvexHull, QhullError

from .motion import MotionEstimator, validated_options


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def correct_orientation(predicted, observed):
    """AB3DMOT's pi-equivalent box-heading correction, made scalar explicit."""
    predicted, observed = wrap_angle(predicted), wrap_angle(observed)
    if math.pi / 2.0 < abs(observed - predicted) < 3.0 * math.pi / 2.0:
        predicted = wrap_angle(predicted + math.pi)
    if abs(observed - predicted) >= 3.0 * math.pi / 2.0:
        predicted += 2.0 * math.pi if observed > 0.0 else -2.0 * math.pi
    return predicted, observed


def rectangle(state):
    """Counterclockwise XY corners of a geometric-center [x,y,z,yaw,l,w,h]."""
    x, y, _, yaw, length, width, _ = state[:7]
    corners = np.array([[length, width], [-length, width],
                        [-length, -width], [length, -width]], dtype=float) * 0.5
    c, s = math.cos(yaw), math.sin(yaw)
    return corners.dot(np.array([[c, s], [-s, c]])) + [x, y]


def polygon_area(points):
    if len(points) < 3:
        return 0.0
    p = np.asarray(points, dtype=float)
    return abs(float(np.dot(p[:, 0], np.roll(p[:, 1], -1)) -
                     np.dot(p[:, 1], np.roll(p[:, 0], -1)))) * 0.5


def cross2(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def clip_polygon(subject, clip):
    """Convex polygon clipping as used by AB3DMOT, with degenerate-edge guards."""
    result = [p.copy() for p in subject]
    for index, edge_end in enumerate(clip):
        edge_start = clip[index - 1]
        edge = edge_end - edge_start
        previous_result, result = result, []
        if not previous_result:
            break
        previous = previous_result[-1]
        prev_distance = cross2(edge, previous - edge_start)
        for current in previous_result:
            distance = cross2(edge, current - edge_start)
            inside, prev_inside = distance >= -1e-9, prev_distance >= -1e-9
            if inside != prev_inside:
                denominator = prev_distance - distance
                if abs(denominator) > 1e-12:
                    fraction = min(1.0, max(0.0, prev_distance / denominator))
                    result.append(previous + fraction * (current - previous))
            if inside:
                result.append(current)
            previous, prev_distance = current, distance
    return result


def giou_3d(a, b):
    """AB3DMOT 3D generalized IoU, adapted to ROS z-up, center-anchored boxes."""
    ra, rb = rectangle(a), rectangle(b)
    intersection_xy = polygon_area(clip_polygon(ra, rb))
    a_bottom, a_top = a[2] - a[6] * 0.5, a[2] + a[6] * 0.5
    b_bottom, b_top = b[2] - b[6] * 0.5, b[2] + b[6] * 0.5
    intersection = intersection_xy * max(0.0, min(a_top, b_top) - max(a_bottom, b_bottom))
    volume_a, volume_b = float(np.prod(a[4:7])), float(np.prod(b[4:7]))
    union = max(1e-12, volume_a + volume_b - intersection)
    try:
        enclosure_xy = float(ConvexHull(np.vstack((ra, rb))).volume)
    except QhullError:
        return -1.0
    enclosure = max(union, enclosure_xy * (max(a_top, b_top) - min(a_bottom, b_bottom)))
    return min(1.0, max(-1.0, intersection / union - (enclosure - union) / enclosure))


@dataclass
class Detection:
    class_id: int
    class_name: str
    score: float
    # [x,y,z,yaw,length,width,height] in the tracking frame.
    state: np.ndarray
    velocity: np.ndarray = None


class Track:
    def __init__(self, identifier, detection, stamp, options):
        self.identifier = identifier
        self.class_id, self.class_name = detection.class_id, detection.class_name
        self.score = detection.score
        self.first_seen = self.last_seen = self.last_prediction = stamp
        self.hits = 1
        self.kf = KalmanFilter(dim_x=10, dim_z=7)
        self.kf.H = np.zeros((7, 10))
        self.kf.H[:7, :7] = np.eye(7)
        self.kf.x[:7, 0] = detection.state
        self.kf.P *= 10.0
        self.kf.P[7:, 7:] *= 1000.0
        self.kf.R = np.diag([options['position_variance']] * 3 +
                            [options['yaw_variance']] + [options['dimension_variance']] * 3)
        if options['use_initial_detector_velocity'] and detection.velocity is not None:
            self.kf.x[7:, 0] = detection.velocity
            self.kf.P[7:, 7:] = np.eye(3) * options['initial_velocity_variance']
        # Separate raw-center motion estimation cannot change association or IDs.
        self.motion = MotionEstimator(self.class_name, options.get('motion'))
        self.motion.observe(detection.state[:2], stamp, detection.score)

    def predict(self, stamp, options):
        dt = stamp - self.last_prediction
        if not math.isfinite(dt):
            raise FloatingPointError('nonfinite prediction interval')
        if dt <= 0.0:
            return
        self.kf.F = np.eye(10)
        self.kf.Q = np.zeros((10, 10))
        for position, velocity in ((0, 7), (1, 8), (2, 9)):
            self.kf.F[position, velocity] = dt
            variance = options['acceleration_std'] ** 2
            self.kf.Q[position, position] = variance * dt ** 4 / 4.0
            self.kf.Q[position, velocity] = self.kf.Q[velocity, position] = variance * dt ** 3 / 2.0
            self.kf.Q[velocity, velocity] = variance * dt ** 2
        self.kf.Q[3, 3] = options['yaw_process_variance'] * dt
        self.kf.Q[4:7, 4:7] = np.eye(3) * options['dimension_process_variance'] * dt
        # Use the full acquisition interval, including an input-stream pause.
        # Do not cap dt or silently saturate covariance to preserve an old ID.
        if not np.isfinite(self.kf.F).all() or not np.isfinite(self.kf.Q).all():
            raise FloatingPointError('nonfinite prediction model')
        with np.errstate(over='raise', invalid='raise'):
            self.kf.predict()
        if not np.isfinite(self.kf.x).all() or not np.isfinite(self.kf.P).all():
            raise FloatingPointError('nonfinite predicted state or covariance')
        self.kf.x[3, 0] = wrap_angle(self.kf.x[3, 0])
        self.last_prediction = stamp

    def update(self, detection, stamp):
        predicted, observed = correct_orientation(self.kf.x[3, 0], detection.state[3])
        self.kf.x[3, 0] = predicted
        measurement = detection.state.copy()
        measurement[3] = observed
        with np.errstate(over='raise', invalid='raise'):
            self.kf.update(measurement.reshape(7, 1))
        if not np.isfinite(self.kf.x).all() or not np.isfinite(self.kf.P).all():
            raise FloatingPointError('nonfinite updated state or covariance')
        self.kf.x[3, 0] = wrap_angle(self.kf.x[3, 0])
        self.kf.x[4:7, 0] = np.maximum(self.kf.x[4:7, 0], 0.01)
        self.last_seen = stamp
        self.hits += 1
        self.score = detection.score
        self.motion.observe(detection.state[:2], stamp, detection.score)

    @property
    def state(self):
        return self.kf.x[:, 0]


# Upstream nuScenes/CenterPoint association thresholds. Retuned time constants
# are intentionally separate from upstream's frame-count lifetime settings.
CLASS_DEFAULTS = {
    'car': ('giou_3d', -0.4, 1),
    'pedestrian': ('giou_3d', -0.5, 1),
    'truck': ('giou_3d', -0.4, 1),
    'trailer': ('giou_3d', -0.3, 3),
    'bus': ('giou_3d', -0.4, 1),
    'motorcycle': ('giou_3d', -0.7, 3),
    'bicycle': ('dist_3d', 6.0, 3),
}


class MultiObjectTracker:
    def __init__(self, options):
        self.options = dict(options)
        self.options['motion'] = validated_options(options.get('motion'))
        self.tracks = []
        self.last_stamp = None
        self.next_id = 1
        self.last_event = 'initializing'
        self.last_input_gap = None

    def reset(self, reason):
        # IDs remain monotonic across clock/frame resets.
        self.tracks = []
        self.last_stamp = None
        self.last_event = reason
        self.last_input_gap = None

    def update(self, detections, stamp):
        if not math.isfinite(stamp) or stamp <= 0.0:
            raise ValueError('detection timestamp must be positive and finite')
        self.last_event = 'ok'
        if self.last_stamp is not None:
            if stamp < self.last_stamp:
                self.reset('backward_timestamp_reset')
            elif stamp == self.last_stamp:
                self.last_event = 'duplicate_timestamp_ignored'
                return None
        previous_stamp = self.last_stamp
        self.last_input_gap = None if previous_stamp is None else stamp - previous_stamp
        self.last_stamp = stamp
        # An input-stream pause is not evidence that every object disappeared.
        # Objects matched in the previous processed frame get one association
        # opportunity at the new stamp, regardless of the elapsed stream gap.
        # Already-unmatched objects retain their ordinary bounded loss lifetime.
        self.tracks = [track for track in self.tracks
                       if track.last_seen == previous_stamp or
                       stamp - track.last_seen <= self.options['max_age_seconds']]
        for track in self.tracks:
            track.predict(stamp, self.options)
        # This bound also caps all-pairs geometry work at max_detections*max_tracks.
        detections = sorted(detections, key=lambda det: det.score, reverse=True)[:self.options['max_detections']]
        unmatched_detections = set(range(len(detections)))
        class_keys = sorted(set((d.class_id, d.class_name) for d in detections))
        for class_key in class_keys:
            det_indices = [i for i, d in enumerate(detections) if (d.class_id, d.class_name) == class_key]
            track_indices = [i for i, t in enumerate(self.tracks) if (t.class_id, t.class_name) == class_key]
            if not track_indices:
                continue
            metric, threshold, _ = CLASS_DEFAULTS[class_key[1]]
            affinity = np.full((len(det_indices), len(track_indices)), -1e9)
            for row, det_index in enumerate(det_indices):
                for col, track_index in enumerate(track_indices):
                    detection = detections[det_index]
                    track = self.tracks[track_index]
                    distance = float(np.linalg.norm(detection.state[:3] - track.state[:3]))
                    gate = max(self.options['distance_gate_m'], threshold if metric == 'dist_3d' else 0.0)
                    if distance > gate:
                        continue
                    affinity[row, col] = -distance if metric == 'dist_3d' else giou_3d(detection.state, track.state)
            if self.options['association'] == 'hungarian':
                rows, columns = linear_sum_assignment(-affinity)
                pairs = list(zip(rows, columns))
            else:
                pairs, used_rows, used_columns = [], set(), set()
                for flat_index in np.argsort(-affinity, axis=None, kind='stable'):
                    row, col = np.unravel_index(flat_index, affinity.shape)
                    if row not in used_rows and col not in used_columns:
                        pairs.append((row, col))
                        used_rows.add(row)
                        used_columns.add(col)
            minimum_affinity = -threshold if metric == 'dist_3d' else threshold
            for row, col in pairs:
                if affinity[row, col] < minimum_affinity:
                    continue
                det_index = det_indices[row]
                self.tracks[track_indices[col]].update(detections[det_index], stamp)
                unmatched_detections.discard(det_index)
        # A resumed stream cannot keep unmatched objects indefinitely. Apply
        # expiry after their matching opportunity, before admitting new objects.
        self.tracks = [track for track in self.tracks
                       if stamp - track.last_seen <= self.options['max_age_seconds']]
        for index in sorted(unmatched_detections):
            if len(self.tracks) >= self.options['max_tracks']:
                self.last_event = 'track_capacity_reached'
                break
            if self.next_id > 0xFFFFFFFF:
                raise OverflowError('uint32 track ID space exhausted; restart explicitly required')
            self.tracks.append(Track(self.next_id, detections[index], stamp, self.options))
            self.next_id += 1
        self.tracks = [t for t in self.tracks if np.isfinite(t.state).all() and np.isfinite(t.kf.P).all()]
        return self.tracks

    def is_confirmed(self, track):
        return track.hits >= CLASS_DEFAULTS[track.class_name][2]

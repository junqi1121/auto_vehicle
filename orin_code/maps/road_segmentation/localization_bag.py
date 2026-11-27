"""Read localization poses offline, preserving acquisition-time corrections."""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def _normalized_quaternion(values):
    """Normalize without overflowing/underflowing for finite nonzero inputs."""
    quaternion = np.asarray(values, dtype=np.float64)
    if not np.isfinite(quaternion).all():
        raise ValueError('orientation contains nonfinite values')
    scale = np.max(np.abs(quaternion))
    if scale == 0:
        raise ValueError('orientation quaternion has zero norm')
    quaternion = quaternion / scale
    return quaternion / np.linalg.norm(quaternion)


def load_localization(path, topic='/localization'):
    """Return positions, rotations, header times (epoch seconds), and metadata.

    Header timestamps must be positive and nondecreasing in bag receive order.
    A repeated timestamp is a correction: its last pose replaces earlier poses.
    Timestamp validation and grouping use integer nanoseconds; conversion to
    float64 occurs only when returning seconds. Frames must be nonempty and
    constant. No ROS master is needed, and stationary poses are retained.
    """
    # Keep importing this module useful on machines without the ROS runtime.
    import rosbag

    positions, quaternions, timestamps_ns = [], [], []
    message_count = 0
    duplicate_stamp_pose_updates = 0
    world_frame = child_frame = None
    with rosbag.Bag(str(Path(path)), 'r') as bag:
        topic_info = bag.get_type_and_topic_info().topics.get(topic)
        if topic_info is None:
            raise ValueError('topic {!r} is missing from {}'.format(topic, path))
        if topic_info.msg_type != 'nav_msgs/Odometry':
            raise ValueError('topic {!r} must contain nav_msgs/Odometry, got {}'.format(
                topic, topic_info.msg_type))

        for _, message, _ in bag.read_messages(topics=[topic]):
            message_count += 1
            context = '{} message {}'.format(topic, message_count)
            if message._type != 'nav_msgs/Odometry':
                raise ValueError('{} has unexpected type {}'.format(context, message._type))
            stamp = message.header.stamp
            if stamp.secs < 0 or not 0 <= stamp.nsecs < 1000000000:
                raise ValueError('{} has an invalid header timestamp'.format(context))
            timestamp_ns = int(stamp.secs) * 1000000000 + int(stamp.nsecs)
            if timestamp_ns <= 0:
                raise ValueError('{} has a zero or negative header timestamp'.format(context))
            if timestamps_ns and timestamp_ns < timestamps_ns[-1]:
                raise ValueError('{} header timestamp went backwards: {} < {}'.format(
                    context, timestamp_ns, timestamps_ns[-1]))

            frame, child = message.header.frame_id, message.child_frame_id
            if not frame.strip() or not child.strip():
                raise ValueError('{} requires nonempty header.frame_id and child_frame_id'.format(
                    context))
            if world_frame is None:
                world_frame, child_frame = frame, child
            elif frame != world_frame or child != child_frame:
                raise ValueError('{} changed frames from {!r}/{!r} to {!r}/{!r}'.format(
                    context, world_frame, child_frame, frame, child))

            pose = message.pose.pose
            position = np.array([pose.position.x, pose.position.y, pose.position.z],
                                dtype=np.float64)
            if not np.isfinite(position).all():
                raise ValueError('{} position contains nonfinite values'.format(context))
            try:
                quaternion = _normalized_quaternion([
                    pose.orientation.x, pose.orientation.y,
                    pose.orientation.z, pose.orientation.w])
            except ValueError as error:
                raise ValueError('{} {}'.format(context, error)) from error

            if timestamps_ns and timestamp_ns == timestamps_ns[-1]:
                same_rotation = (np.allclose(quaternion, quaternions[-1], rtol=0, atol=1e-12)
                                 or np.allclose(quaternion, -quaternions[-1],
                                                rtol=0, atol=1e-12))
                if not np.array_equal(position, positions[-1]) or not same_rotation:
                    duplicate_stamp_pose_updates += 1
                positions[-1], quaternions[-1] = position, quaternion
            else:
                timestamps_ns.append(timestamp_ns)
                positions.append(position)
                quaternions.append(quaternion)

    if len(timestamps_ns) < 2:
        raise ValueError('{} requires at least two distinct header timestamps, got {}'.format(
            topic, len(timestamps_ns)))
    # Split whole seconds from fractional seconds instead of first rounding the
    # entire nanosecond count to float64 (which can add an extra rounding error).
    times = np.array([stamp // 1000000000 + (stamp % 1000000000) * 1e-9
                      for stamp in timestamps_ns], dtype=np.float64)
    metadata = {
        'message_count': message_count,
        'unique_timestamps': len(timestamps_ns),
        'duplicate_timestamps_removed': message_count - len(timestamps_ns),
        'duplicate_stamp_pose_updates': duplicate_stamp_pose_updates,
        'world_frame': world_frame,
        'child_frame': child_frame,
        'source_time_range': [float(times[0]), float(times[-1])],
    }
    return np.asarray(positions), Rotation.from_quat(quaternions), times, metadata

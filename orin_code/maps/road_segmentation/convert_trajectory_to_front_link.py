#!/usr/bin/env python3
"""Export front_link poses in the original SLAM world, at reference XY density.

LIO-SAM trajectory.pcd contains world positions of the LiDAR reference point.
Its matching transformations.pcd supplies RPY (Rz @ Ry @ Rx) and scan times.
Here helios_link means the actual `helios` child frame in the supplied launch.
The reference TXT supplies only spacing; its map, poses and times are not used.

Run with no arguments for the inputs used in this workspace. --check performs
the complete conversion and verification without writing a file.
"""

from __future__ import annotations

import argparse
import io
import json
import os
from pathlib import Path
import shlex
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from pcd_io import read_pcd, xyz_array


ROOT = Path(__file__).resolve().parent


def load_key_poses(trajectory_path, transformations_path):
    """Load corresponding key poses; never infer attitude from path tangents."""
    trajectory = read_pcd(trajectory_path)
    poses = read_pcd(transformations_path)
    for label, data, fields in (
        ("trajectory", trajectory, ("x", "y", "z", "intensity")),
        ("transformations", poses,
         ("x", "y", "z", "intensity", "roll", "pitch", "yaw", "time")),
    ):
        for field in fields:
            if field not in (data.dtype.names or ()):
                raise ValueError(f"{label} is missing field {field}")
            if data[field].ndim != 1 or not np.isfinite(data[field]).all():
                raise ValueError(f"{label}.{field} must contain finite scalar values")
    if len(trajectory) != len(poses) or len(poses) < 2:
        raise ValueError("trajectory and transformations need matching counts >= 2")
    for field in ("x", "y", "z", "intensity"):
        if not np.array_equal(trajectory[field], poses[field]):
            raise ValueError(f"trajectory and transformations differ in {field}")
    if not np.array_equal(poses["intensity"], np.arange(len(poses))):
        raise ValueError("keyframe indices must be ordered 0 through N-1")
    times = np.asarray(poses["time"], dtype=np.float64)
    if np.any(np.diff(times) <= 0):
        raise ValueError("source times must be strictly increasing")
    rpy = np.column_stack([poses[name] for name in ("roll", "pitch", "yaw")])
    return xyz_array(poses).astype(np.float64), Rotation.from_euler("xyz", rpy), times


def read_static_mounts(tf_launch, base_frame, child_frames):
    """Read active ROS1 static mounts; Euler arguments are yaw, pitch, roll."""
    transforms = {}
    for node in ET.parse(tf_launch).getroot().iter("node"):
        if (node.get("pkg"), node.get("type")) != ("tf", "static_transform_publisher"):
            continue
        args = shlex.split(node.get("args", ""))
        if len(args) not in (9, 10):
            continue
        parent, child = args[-3:-1]
        if parent != base_frame or child not in child_frames:
            continue
        if child in transforms:
            raise ValueError(f"multiple active transforms for {base_frame} -> {child}")
        values = np.asarray([float(value) for value in args[:-3]], dtype=float)
        if not np.isfinite(values).all():
            raise ValueError(f"non-finite transform for {child}")
        if len(args) == 9:
            # scipy extrinsic xyz implements Rz(yaw) @ Ry(pitch) @ Rx(roll).
            rotation = Rotation.from_euler("xyz", values[[5, 4, 3]])
        else:
            rotation = Rotation.from_quat(values[3:7])
        transforms[child] = rotation, values[:3]
    for child in child_frames:
        if child not in transforms:
            raise ValueError(f"missing active static transform {base_frame} -> {child}")
    return transforms


def read_relative_transform(tf_launch, base_frame="base_link",
                            lidar_frame="helios", target_frame="front_link"):
    """Return T_lidar_target = inverse(T_base_lidar) @ T_base_target."""
    transforms = read_static_mounts(tf_launch, base_frame, (lidar_frame, target_frame))
    r_base_lidar, t_base_lidar = transforms[lidar_frame]
    r_base_target, t_base_target = transforms[target_frame]
    inverse = r_base_lidar.inv()
    return inverse * r_base_target, inverse.apply(t_base_target - t_base_lidar)


def transform_poses(positions, rotations, relative_rotation, relative_translation):
    """Right-compose each world pose with the fixed reference-point transform."""
    return (np.asarray(positions, dtype=float) + rotations.apply(relative_translation),
            rotations * relative_rotation)


def reference_spacing(path):
    """Mean XY segment length = reference path length / (pose count - 1)."""
    reference = np.loadtxt(path, dtype=np.float64, ndmin=2)
    if reference.shape[0] < 2 or reference.shape[1] != 8:
        raise ValueError("reference TXT must have >= 2 rows of t x y z qx qy qz qw")
    if not np.isfinite(reference).all():
        raise ValueError("reference TXT contains non-finite values")
    spacing = float(np.linalg.norm(np.diff(reference[:, 1:3], axis=0), axis=1).mean())
    if not np.isfinite(spacing) or spacing <= 0:
        raise ValueError("reference must have positive mean XY spacing")
    return spacing


def resample_poses(positions, rotations, times, spacing):
    """Linear XYZ/time and shortest-path SLERP at uniform XY arc stations.

Preserve the exact endpoints; the final interval may be shorter than spacing.
Zero XY segments are rejected because their timestamps/attitudes cannot be
represented unambiguously by strictly increasing spatial interpolation knots.
    """
    positions = np.asarray(positions, dtype=np.float64)
    times = np.asarray(times, dtype=np.float64)
    if (positions.ndim != 2 or positions.shape[1] != 3 or len(positions) < 2
            or times.shape != (len(positions),)
            or rotations.as_quat().shape != (len(positions), 4)):
        raise ValueError("expected matching Nx3 positions, N rotations and N times, N >= 2")
    if not np.isfinite(positions).all() or not np.isfinite(times).all():
        raise ValueError("positions and times must be finite")
    if np.any(np.diff(times) <= 0):
        raise ValueError("source times must be strictly increasing")
    if not np.isfinite(spacing) or spacing <= 0:
        raise ValueError("spacing must be finite and positive")
    source_s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1))]
    if not np.isfinite(source_s).all() or np.any(np.diff(source_s) <= 0):
        raise ValueError("source poses must have positive consecutive XY distances")
    sample_s = np.arange(0., source_s[-1], spacing)
    tolerance = 8 * np.finfo(float).eps * max(1., source_s[-1])
    if len(sample_s) > 1 and source_s[-1] - sample_s[-1] <= tolerance:
        sample_s[-1] = source_s[-1]
    else:
        sample_s = np.r_[sample_s, source_s[-1]]
    xyz = np.column_stack([np.interp(sample_s, source_s, positions[:, i]) for i in range(3)])
    # Interpolate relative times to avoid unnecessary arithmetic on epoch seconds.
    timestamps = np.interp(sample_s, source_s, times - times[0]) + times[0]
    timestamps[[0, -1]] = times[[0, -1]]
    quaternions = Slerp(source_s, rotations)(sample_s).as_quat()
    quaternions /= np.linalg.norm(quaternions, axis=1, keepdims=True)
    if quaternions[0, 3] < 0:
        quaternions[0] *= -1
    for index in range(1, len(quaternions)):
        if np.dot(quaternions[index - 1], quaternions[index]) < 0:
            quaternions[index] *= -1
    return np.column_stack([timestamps, xyz, quaternions]), sample_s


def _validate_rows(rows):
    if rows.ndim != 2 or rows.shape[1] != 8 or len(rows) < 2 or not np.isfinite(rows).all():
        raise ValueError("output must contain finite rows of t x y z qx qy qz qw")
    if np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError("output times are not strictly increasing at TXT precision")
    if np.max(np.abs(np.linalg.norm(rows[:, 4:], axis=1) - 1.)) > 2e-9:
        raise ValueError("output quaternions must have unit length")
    if np.any(np.sum(rows[:-1, 4:] * rows[1:, 4:], axis=1) < 0):
        raise ValueError("output quaternion signs are discontinuous")


def _write_text(path, content):
    """Publish a complete TXT atomically, without leaving a partial result."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="ascii", newline="\n",
                                         dir=str(path.parent), prefix=path.name + ".",
                                         suffix=".partial", delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(content)
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=ROOT / "pcd2/trajectory.pcd")
    parser.add_argument("--transformations", type=Path, default=ROOT / "pcd2/transformations.pcd")
    parser.add_argument("--tf-launch", type=Path, default=Path("/home/paper/launch/tf.launch"))
    parser.add_argument("--reference", type=Path,
                        default=Path("/home/paper/planner_ws/src/path_tracker/trajectory/new_smooth.txt"))
    parser.add_argument("--output", type=Path, default=ROOT / "pcd2/trajectory_front_link.txt")
    parser.add_argument("--check", action="store_true", help="verify and report without writing")
    args = parser.parse_args(argv)
    output = args.output.resolve()
    for source in (args.trajectory, args.transformations, args.tf_launch, args.reference):
        if output == source.resolve() or (output.exists() and output.samefile(source)):
            raise ValueError("output must differ from every input file")
    positions, rotations, times = load_key_poses(args.trajectory, args.transformations)
    relative_rotation, relative_translation = read_relative_transform(args.tf_launch)
    front_positions, front_rotations = transform_poses(
        positions, rotations, relative_rotation, relative_translation)
    spacing = reference_spacing(args.reference)
    rows, stations = resample_poses(front_positions, front_rotations, times, spacing)
    _validate_rows(rows)

    # Check both sides of the rigid transform, not just the resampled path.
    inverse_rotation = relative_rotation.inv()
    inverse_translation = -inverse_rotation.apply(relative_translation)
    restored_positions, restored_rotations = transform_poses(
        front_positions, front_rotations, inverse_rotation, inverse_translation)
    position_error = float(np.max(np.abs(restored_positions - positions)))
    angle_error = float(np.linalg.norm((restored_rotations.inv() * rotations).as_rotvec(), axis=1).max())
    if position_error > 1e-9 or angle_error > 1e-10:
        raise ValueError("reference-point transform failed round-trip verification")

    stream = io.StringIO()
    np.savetxt(stream, rows, fmt="%.9f", delimiter=" ")
    content = stream.getvalue()
    serialized_rows = np.loadtxt(io.StringIO(content), ndmin=2)
    _validate_rows(serialized_rows)
    np.testing.assert_allclose(serialized_rows[[0, -1], 1:4], front_positions[[0, -1]],
                               rtol=0, atol=5.1e-10)
    np.testing.assert_allclose(serialized_rows[[0, -1], 0], times[[0, -1]], rtol=0, atol=1e-9)
    if not args.check:
        _write_text(output, content)
    summary = {
        "output": str(output), "written": not args.check,
        "world_frame": "unchanged source PCD world", "pose_frame": "front_link",
        "lidar_frame": "helios", "source_poses": len(positions), "output_poses": len(rows),
        "xy_arc_length_m": float(stations[-1]), "xy_arc_spacing_m": spacing,
        "last_arc_interval_m": float(stations[-1] - stations[-2]),
        "source_time_range": [float(times[0]), float(times[-1])],
        "roundtrip_position_max_error_m": position_error,
        "roundtrip_angle_max_error_rad": angle_error,
        "format": "timestamp x y z qx qy qz qw; 9 decimals; no header",
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

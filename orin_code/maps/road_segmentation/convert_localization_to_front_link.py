#!/usr/bin/env python3
"""Convert recorded localization to a front_link path in its original world.

--pose-frame is explicit because FAST-LIO `body` and the named physical `imu`
frame have different axes in this installation. body has the IMU origin and
base_link-aligned axes, as used by odom_correction.py. Its full 3D orientation
is preserved here; this export does not flatten roll/pitch like the live TF.
The imu option instead applies the literal physical IMU mounting transform.

Example:
  python3 -B convert_localization_to_front_link.py --pose-frame body

Reference TXT contributes only mean XY spacing and the eight-column format.
Same-header-stamp republishes retain the final localization correction.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
from pathlib import Path

import numpy as np

from convert_trajectory_to_front_link import (
    ROOT, _validate_rows, _write_text, read_static_mounts,
    reference_spacing, resample_poses, transform_poses,
)
from localization_bag import load_localization


def localization_to_front_transform(tf_launch, pose_frame):
    """Return T_source_front for the explicitly selected source-axis convention."""
    mounts = read_static_mounts(tf_launch, "base_link", ("imu", "front_link"))
    imu_rotation, imu_translation = mounts["imu"]
    front_rotation, front_translation = mounts["front_link"]
    if pose_frame == "body":
        # FAST-LIO body's origin is at the IMU, but its axes align with base.
        return front_rotation, front_translation - imu_translation
    if pose_frame == "imu":
        return (imu_rotation.inv() * front_rotation,
                imu_rotation.inv().apply(front_translation - imu_translation))
    raise ValueError("pose_frame must be body or imu")


def _fingerprint(path):
    path = Path(path)
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    stat = path.stat()
    return {"path": str(path.resolve()), "size": stat.st_size,
            "mtime_ns": stat.st_mtime_ns, "sha256": digest.hexdigest()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path,
                        default=Path("/home/paper/rosbags/2026-11-01-19-12-16.bag"))
    parser.add_argument("--topic", default="/localization")
    parser.add_argument("--pose-frame", choices=("body", "imu"), required=True,
                        help="body: IMU origin/base axes; imu: literal physical mounting")
    parser.add_argument("--tf-launch", type=Path, default=Path("/home/paper/launch/tf.launch"))
    parser.add_argument("--reference", type=Path,
                        default=Path("/home/paper/planner_ws/src/path_tracker/trajectory/new_smooth.txt"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check", action="store_true", help="validate without writing TXT/report")
    args = parser.parse_args(argv)
    suffix = "_front_link.txt" if args.pose_frame == "body" else "_front_link_imu_tf.txt"
    output = (args.output or ROOT / "outputs_localization" / (args.bag.stem + suffix)).resolve()
    report_path = output.with_suffix(".json")
    if output == report_path:
        raise ValueError("trajectory output must use a different extension than .json")
    sources = (args.bag, args.tf_launch, args.reference)
    for destination in (output, report_path):
        for source in sources:
            if (destination == source.resolve()
                    or (destination.exists() and destination.samefile(source))):
                raise ValueError("trajectory/report must not overwrite any input")
    fingerprints = [_fingerprint(source) for source in sources]
    positions, rotations, times, metadata = load_localization(args.bag, args.topic)
    if args.pose_frame == "body" and metadata["child_frame"] != "body":
        raise ValueError("body convention requires the recorded child_frame_id to be body")
    if args.pose_frame == "imu" and metadata["child_frame"] not in ("body", "imu"):
        raise ValueError("literal imu convention requires recorded child frame body or imu")

    relative_rotation, relative_translation = localization_to_front_transform(
        args.tf_launch, args.pose_frame)
    front_positions, front_rotations = transform_poses(
        positions, rotations, relative_rotation, relative_translation)
    spacing = reference_spacing(args.reference)
    rows, stations = resample_poses(front_positions, front_rotations, times, spacing)
    _validate_rows(rows)

    inverse_rotation = relative_rotation.inv()
    restored_positions, restored_rotations = transform_poses(
        front_positions, front_rotations, inverse_rotation,
        -inverse_rotation.apply(relative_translation))
    position_error = float(np.max(np.abs(restored_positions - positions)))
    angle_error = float(np.linalg.norm((restored_rotations.inv() * rotations).as_rotvec(), axis=1).max())
    if position_error > 1e-9 or angle_error > 1e-10:
        raise ValueError("reference-point transform failed round-trip verification")
    np.testing.assert_allclose(np.diff(stations)[:-1], spacing, atol=1e-10, rtol=0)
    if not 0 < stations[-1] - stations[-2] <= spacing + 1e-10:
        raise ValueError("invalid final arc interval")

    stream = io.StringIO()
    np.savetxt(stream, rows, fmt="%.9f", delimiter=" ")
    content = stream.getvalue()
    serialized = np.loadtxt(io.StringIO(content), ndmin=2)
    _validate_rows(serialized)
    np.testing.assert_allclose(serialized[[0, -1], 1:4], front_positions[[0, -1]],
                               atol=5.1e-10, rtol=0)
    np.testing.assert_allclose(serialized[[0, -1], 0], times[[0, -1]], atol=1e-9, rtol=0)
    for source, before in zip(sources, fingerprints):
        if _fingerprint(source) != before:
            raise ValueError(f"input changed during conversion: {source}")
    relative_matrix = np.eye(4)
    relative_matrix[:3, :3] = relative_rotation.apply(np.eye(3)).T
    relative_matrix[:3, 3] = relative_translation
    summary = {
        "output": str(output), "report": str(report_path), "written": not args.check,
        "inputs": fingerprints, "topic": args.topic, "source": metadata,
        "world_frame": metadata["world_frame"], "output_pose_frame": "front_link",
        "source_axis_convention": args.pose_frame,
        "body_convention": "IMU origin; base_link axes; full 3D attitude retained",
        "time_policy": "header stamp; last bag record for each equal integer-nanosecond stamp",
        "reference_usage": "mean XY spacing and eight-column format only",
        "source_to_front_matrix": relative_matrix.tolist(),
        "output_poses": len(rows), "xy_arc_length_m": float(stations[-1]),
        "xy_arc_spacing_m": spacing,
        "last_arc_interval_m": float(stations[-1] - stations[-2]),
        "roundtrip_position_max_error_m": position_error,
        "roundtrip_angle_max_error_rad": angle_error,
        "serialized_quaternion_norm_max_error": float(
            np.max(np.abs(np.linalg.norm(serialized[:, 4:], axis=1) - 1))),
        "first_pose": serialized[0].tolist(), "last_pose": serialized[-1].tolist(),
        "format": "timestamp x y z qx qy qz qw; 9 decimals; no header",
    }
    if not args.check:
        _write_text(output, content)
        _write_text(report_path, json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

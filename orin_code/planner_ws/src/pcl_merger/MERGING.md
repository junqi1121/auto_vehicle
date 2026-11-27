# TF-based dual-LiDAR merging

The existing planning launch still runs `two_pcl_merge_node`, subscribing to
`/helios_points` and `/e1_points` and publishing `/merged_points` in
`base_link`. The merger now obtains each sensor-to-target transform from TF
using the message's actual `frame_id` and timestamp. Intensity, ring, time,
and other point fields are copied unchanged. Organized cloud row padding is
respected and XYZ fields are read/written with memcpy.

## Why the old merged cloud differed from raw clouds

The previous merger embedded independent calibration quaternions. RViz uses
the separate transforms published by `~/launch/tf.launch` when displaying raw
clouds. The rotations did not match:

| Sensor | Old merger roll / pitch / yaw (degrees) | Current TF launch roll / pitch / yaw (degrees) |
| --- | --- | --- |
| Helios | -4.297 / 2.578 / -1.604 | -0.859 / 0.859 / -1.604 |
| E1 | -2.865 / 4.870 / 0.000 | -1.146 / 3.151 / 0.000 |

Translations matched. The rotational differences explain why raw clouds and
merged clouds can disagree even while the vehicle is stationary. Ground
points can move by tens of centimetres at typical obstacle-detection ranges,
which also affects the height ROI.

The merger now uses the same live TF authority as RViz. No sensor mounting
angles or translations in `~/launch/tf.launch` were changed. A correct TF
mounting calibration can include roll/pitch; removing all rotation from the
cloud would discard that calibration.

`pcl_merger/launch/tf_boardcaster.launch` is a separate legacy calibration
file and is not included by the current planning launch. Do not start it
alongside `~/launch/tf.launch`, since both would publish transforms for the
same sensor frames with different values. The new merger follows whichever
live TF is present, so conflicting TF publishers must be resolved at source.

## Timing and missing transforms

`two_pcl_merge.launch` exposes:

- `target_frame: base_link` — actual TF target, not just an output label.
- `tf_timeout: 0.05` — seconds allowed for each TF lookup.
- `max_stamp_skew: 0.1` — maximum sensor timestamp interval accepted by the
  approximate-time synchronizer, in seconds.

If a transform or point layout is invalid/unavailable, the pair is skipped
with a warning. There is no fallback to the old hardcoded matrices. If pairs
stop arriving, inspect sensor timestamps and TF availability.

The merged message retains the Helios header timestamp, as before. Each
sensor's extrinsic transform is queried at its own timestamp. This is not
motion compensation between different acquisition times, and it does not
deskew individual points within a scan. Residual misalignment while moving
can therefore need synchronization/deskew work after static alignment is
verified. Per-point time fields remain in their original sensor convention.

## Inspect on the vehicle

Restart the planning launch to load the new merger executable and shorter
rollout configuration. In RViz while stationary:

1. Set Fixed Frame to `base_link` and cloud Decay Time to zero.
2. Display `/helios_points`, `/e1_points`, and `/merged_points` in different colours.
3. Compare matching road, wall and pole surfaces.

Each raw cloud and its corresponding part of the merged cloud should now
use the same sensor calibration. If they agree but all are still tilted
against a physically level road, inspect the mounting calibration and the
definition of `base_link`. If the issue appears only with Fixed Frame `map`,
inspect the upstream map/odom/body attitude transforms. Ground should only
be expected horizontal where the physical road and reference frame are level.

This update was compiled in isolation under
`/home/paper/interaction/.runtime/rollout15-merger-tf-update`. No ROS masters,
vehicle processes, runtime tests, or recordings were started.

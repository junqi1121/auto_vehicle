# Dual-sensor ground segmentation

The usual `bash ~/5_planning.bash` now starts:

```
/helios_points -> /patchworkpp/helios (independent Patchwork++) --+
                                                              +-> /patchworkpp/merged -> existing obstacle grid
/e1_points     -> /patchworkpp/e1     (independent Patchwork++) --+
```

The original raw `/merged_points` publisher remains available. It is no longer
the input to the default ground-segmentation pipeline.

Both fitters use the existing sensor-to-base_link TF at acquisition time. Their
polar patches are centred on their own sensor, with axes aligned to base_link
after mounting rotation is applied. Road height is `input_ground_z`. Runtime
sensor height comes from TF, including for E1; the old standalone launch height
arguments remain accepted but do not override TF in sensor-centred mode.

Each fitter is capped at 10 Hz with one OpenMP thread. The algorithm's adaptive
history is independent. No additional voxel/downsampling filter is introduced.

## Existing outputs stay the same

- `/patchworkpp/merged/ground` and `/patchworkpp/merged/nonground`: PointCloud2,
  in base_link, stamped with the acquisition time of the older scan in the pair.
- `/patchworkpp/merged/status`: combined-pipeline status.
- `/patchworkpp/merged/valid`: whether a recent pair was successfully combined.
- `/local_obstacles/grid`, `/local_obstacles/valid`, tracker and collision topics:
  unchanged.

Individual debug outputs are `/patchworkpp/helios/{ground,nonground,status}` and
`/patchworkpp/e1/{ground,nonground,status}`. Individual classified clouds also use
base_link coordinates, with each sensor's own acquisition timestamp.

The internal `/patchworkpp/helios/classified` and `/patchworkpp/e1/classified`
topics carry `patchworkpp/ClassifiedCloud`: one acquisition header, an explicit
valid/error flag, and both ground/nonground PointCloud2 results. This prevents
cross-topic losses or ordering from splitting one classification. The existing
individual PointCloud2 outputs are still available for RViz and recording.
Both class headers must match the acquisition header. Scan pairs must be within
0.1 s. Each acquisition is used once; no missing sensor is replaced by a reused
cloud. Each sensor has an 8-acquisition buffer. Matches within 0.02 s are used
immediately; looser matches wait up to 0.03 s for a closer result before falling
back within the unchanged 0.1 s limit. An invalid acquisition clears only its own
sensor's pending queue, preserving healthy work from the other sensor.

The fitting limiter advances a scheduled deadline with 10 ms jitter tolerance,
so input timing jitter does not halve the effective rate. It does not generate
new scans or guarantee 10 Hz under CPU overload. Fitters keep one input slot to
avoid a backlog of old scans; the classification subscribers have four slots.
The merger uses a 10 ms wall timer for pairing and health checks. Parameters
`max_stamp_skew`, `preferred_stamp_skew`, `sync_wait`, `sync_queue_size` and
`cloud_timeout` are in `config/merged.yaml`.

 Each fitter applies its sensor's static mounting TF to put
points in base_link. The combiner joins those coordinates directly, without
inter-scan motion compensation and without map/odom TF lookups. It keeps the
older acquisition stamp for conservative freshness checks. A moving vehicle can
therefore have a small alignment difference between the two acquisition times.
It does not treat a missing sensor as an empty, healthy cloud. On a missing or
invalid input it reports invalid and stops producing combined evidence. The
downstream obstacle grid retains its last valid map without age-based expiry;
the collision detector and rollout planner also keep using that map until it is
explicitly invalidated or replaced. The sensor/combiner freshness checks remain
enabled independently of the grid's no-expiry policy.

The full-height vehicle mask is applied before fitting and again after fusion.
Near-ground recovery is enabled independently in both sensor YAML files and
retained after fusion as a common post-filter. In restored base_link coordinates,
the override box is x=[-30,30] m and y=[-30,30] m, enclosing the entire existing
30 m radial coverage, including beside and behind the vehicle. Surviving
nonground points within 0.25 m of input_ground_z=0 are recovered as ground across
that coverage. Existing radial limits and the full-height self mask still apply;
the larger box does not extend sensor range. The height band is measured against
the configured base_link ground Z, not a newly fitted local road plane. This
intentionally hides low obstacles/kerbs in that band throughout the coverage; the existing mapped road boundary remains independent of this recovery. No ground-vs-nonground voting is added: ground evidence
from one sensor does not erase another sensor's nonground evidence.

## Tuning and rebuilding

Each sensor loads one complete, independent tuning file:

- `config/helios.yaml`: all Helios ground-fitting parameters.
- `config/e1.yaml`: all E1 ground-fitting parameters.

Edit `th_dist`, `th_seeds`, TGR, vertical thresholds, patch layout or the sensor's
self mask in its own file. Neither sensor inherits values from `params.yaml` or
`merged.yaml`. Their existing effective settings were copied without changes.

`config/merged.yaml` controls the combiner's output range, common post-fusion
self mask and near-ground override. Its plane-fitting values apply only to the
legacy single merged-cloud mode, not the two sensor instances. The combined
post-filter can still remove/reclassify points from either sensor.

In each sensor file, `coverage_min_r`/`coverage_max_r` specify base-centred
coverage; internal radial bounds and sensor height are calculated from the
mounting TF. The processing rate remains controlled by the launch parameters.
Restart planning after changing YAML settings; no rebuild is required.

Patches with fewer than the sensor's `num_min_pts` are classified as ground
without fitting a plane, for both sensors. This reduces sparse-patch false
positives, but also removes sparse returns from real obstacles and kerbs.
Patches at or above that threshold retain the normal Patchwork++ checks.

Helios additionally sets `force_ground_ring_ids: [0, 1]`: the two lowest laser
channels, corresponding to the nearest visible road scan rings. These are
physical laser ring IDs, not CZM processing regions. Their points still take
part in plane fitting. Any surviving nonground returns from these channels
are moved to ground before publishing, so this affects both Helios and combined
classified outputs. Vehicle self-masking and coverage limits are unchanged.
This override has no height gate and also hides real objects and kerbs struck
by these two channels; other channels can still supply obstacle evidence.
Set `force_ground_ring_ids: []` in `config/helios.yaml` to disable it. E1 leaves
the setting absent (disabled). The Helios status topic reports
`forced_ring_reclassified` to show how many points were moved on that scan.

The grid keeps its current 0.10 m cells, 5-point occupancy threshold and 1.75 m
base_link obstacle-height limit. These are still in the planner's
`config/nonground_obstacle_grid.yaml`.

`~/local_planner_ws/build_patchwork.bash` builds both `sensor_preview` and
`classified_cloud_merger`. The planner bridge scripts run those binaries without
requiring a new workspace source command.

For a manual inspection after restarting planning:

```bash
rostopic echo /patchworkpp/merged/status
rostopic echo /local_obstacles/status
```

Compare the per-sensor nonground clouds with the combined cloud in RViz. Ground
classification and CPU load require vehicle verification; they have not been
measured on a live ROS master as part of this change.

Per-sensor status includes received/processed counts and Hz, intentional rate
skips, invalid frames, processing milliseconds and near-ground recovered points.
Merged status includes fused count/Hz and per-sensor queue, received, invalid,
duplicate/old, expired, overflow, unmatched/superseded, invalid-flush and failed
fusion counters. Input frames lost before a callback under transport/CPU overload
are not included in intentional rate skips. Rates are averages since node start.

After changing the code, rebuild and restart planning normally with
`bash ~/5_planning.bash`. Existing topic names, occupancy parameters and static-TF
fusion stay unchanged; no map/odom motion compensation is introduced. This update
was compiled offline without starting nodes or modifying a running ROS master;
10 Hz throughput and classification quality still require vehicle verification.

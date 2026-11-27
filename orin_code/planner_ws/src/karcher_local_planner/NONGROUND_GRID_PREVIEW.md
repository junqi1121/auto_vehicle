# Shared nonground obstacle grid

The normal `~/5_planning.bash` launch now uses the same grid for active collision
checking, rollout candidate checks and committed-path validation:

```
/merged_points -> Patchwork++ -> /patchworkpp/merged/nonground
  -> /local_obstacles/grid -> collision_detector -> /collision_data
                           -> rollout_replanner + validate_path
```

The main launch defaults to `obstacle_source:=grid`. Neither collision consumer
subscribes to or waits for `/obstacle_detector/objects` in this mode. The legacy
box detector is disabled by default to avoid running a second perception pipeline.
Tracker path selection, control topics and stop/slow codes are unchanged.

## Start and display

Restart the usual planning launch yourself to load the installed binaries and
configuration. Stop any standalone Patchwork++ instance first to avoid duplicates:

```bash
bash ~/5_planning.bash
```

In an existing RViz window, set **Fixed Frame: map**, add **Map** and select
**`/local_obstacles/grid`** (`nav_msgs/OccupancyGrid`). The horizontal grid plane
follows `base_link` height in `map` at the cloud acquisition time. Set `z_offset`
(default 0.0 m) in `config/nonground_obstacle_grid.yaml` for a display offset;
positive raises it and negative lowers it. Restart planning after changing it.
The horizontal grid follows vehicle yaw while its published frame remains `map`;
collision checking remains in XY. `/local_obstacles/status`
reports `grid_z_m` and `z_offset_m`. Black cells are occupied;
grey cells are unknown. The map is latched, so new displays receive the latest
map immediately. The last valid grid is retained without age-based expiry.
`/local_obstacles/valid` reports explicit validity, not update freshness.

Add **MarkerArray** `/collision_detector/prediction_markers` for cyan checking
footprints, a red/yellow first contacting footprint and an orange blocking cell.
Add **MarkerArray** `/rollout_replanner/markers` for the rollout candidates.
A ready-made RViz configuration is available:

```bash
source ~/planner_ws/devel/setup.bash
rviz -d ~/planner_ws/src/karcher_local_planner/rviz/obstacle_grid.rviz
# Alternatively, launch planning with an extra RViz window:
roslaunch ~/launch/5_planning.launch grid_rviz:=true
```

Use only one planning launch. The last command is an alternative startup, not a
command to run alongside an existing planning launch.

```bash
rostopic echo /local_obstacles/status
rostopic echo /local_obstacles/valid
rostopic echo /collision_detector/status
rostopic echo /collision_data
rostopic echo /rollout_replanner/status
```

Collision status reports the selected source, grid age/health, occupied-cell and
query counts, blocking-cell map coordinates and existing stop/release diagnostics.
Grid status reports masked returns, above-ceiling returns (`above_height`),
`max_obstacle_z_m`, `height_frame`, range filtering, window-cropped points,
window extents, cell dimensions, yaw, point threshold and compute time. These help distinguish unavailable perception from an actual grid contact.

## Point filtering, range and timing

- Patchwork++ uses merged points in `base_link`, with `max_r: 30.0` in
  `~/local_planner_ws/src/patchworkpp/config/merged.yaml`. This is a radial
  segmentation limit, not a guarantee of LiDAR observations or detection at 30 m.
  Ground thresholds (`th_dist: 0.03`, `th_seeds: 0.08`, TGR enabled) are retained.
  The outer-ring learned-threshold lookup is guarded against out-of-bounds access.
- The vehicle-return rectangle is x=[-1.2, 2.8], y=[-0.9, 0.9] in `base_link`,
  at every Z value. It ends at the front E1 sensor. The merged adapter applies
  it before segmentation; the grid keeps a matching defensive mask.
- The existing near-ground override also remains: x=[2.8, 4.0], y=[-1.35, 1.35],
  height within 0.25 m of configured ground. Points moved to ground by that rule
  do not appear as obstacles in this layer, including real low objects there.
- The grid accepts only finite nonground points inside Patchwork's actual
  `min_r < radius <= max_r`. Unclassified returns beyond its range do not mark
  obstacles. It also rejects points with `base_link.z > max_obstacle_z` (default
  **1.75 m**) before cell counting and map projection. The threshold is relative
  to the `base_link` origin, not absolute map altitude or the grid display plane;
  points at exactly 1.75 m remain eligible. No new lower height cutoff is added.
  If an alternate input frame is configured, its points are transformed into
  `base_link` at acquisition time for this height check. Missing/invalid height
  TF invalidates the grid rather than bypassing filtering. There is no second
  plane fit or box cluster minimum.
- Patchwork's original `/patchworkpp/merged/nonground` output is unchanged and
  can still show high returns. Those returns no longer contribute to the shared
  grid consumed by collision detection and rollout/committed-path validation.
- A cell is occupied (100) only with **at least 8 eligible points in that same
  0.20 m cell and same cloud**. Counts reset each cloud; high returns do not count
  toward the threshold. Edit `min_points_per_cell` in
  `config/nonground_obstacle_grid.yaml` to tune noise rejection, which can also
  discard sparse real returns. Counts are not accumulated over time.
- Every cloud creates a fresh **vehicle-heading-aligned rectangular window**,
  published in `map`. Default coverage, measured horizontally from `base_link`,
  is 30 m forward, 3 m behind, 15 m left and 15 m right. One cell pads each
  boundary: at 0.20 m resolution this is **167x152 cells (25384 total)**,
  or 33.4x30.4 m. The cell budget
  remains 500000. Points outside the configured window are deliberately cropped
  and counted as `outside_window`; cropping does not invalidate perception.
  TF and grid yaw are frozen at cloud acquisition time, preserving map
  coordinates while the vehicle moves. Roll/pitch are excluded from grid
  orientation so the plane remains horizontal; full point TF is applied before
  projection. Patchwork still segments a 30 m radial range at up to 5 Hz;
  collision checks run at 10 Hz.
- Cells without sufficient evidence are **unknown (-1), not proven free space**.
  The default `grid_unknown_is_obstacle: false` skips them. Setting it true will
  generally block paths because this is an obstacle-evidence map, not a complete
  observed-free-space/traversability map. No extra obstacle inflation is applied;
  the existing padded vehicle footprint is used by both consumers.

The shared checker tests the full footprint against whole cell rectangles,
including its interior. It checks the current footprint and swept path samples;
translation/heading steps are at most 0.15 m / 0.025 rad in grid mode. These are
sampled checks, not an exact continuous-volume solver. Work is bounded and scans
only each footprint's cell bounds, rather than the entire map per pose.

Missing, malformed, untransformable or explicitly invalid grid data causes
active **stop code 1** and invalid rollout output; there is no automatic fallback
to boxes. Cloud/grid header ages, grid receipt ages and validity-message ages are
not checked by the grid builder, active collision detector or rollout planner.
The producer has no stale-cloud watchdog; the last successful grid and its
validity remain in use if updates stop. The grid retains its acquisition stamp
and map origin, with no timestamp rewriting or fake empty replacement grid.
Upstream sensor/combiner checks remain independent: if they stop producing clouds,
the last valid obstacle grid remains available. Missing TF or malformed new data
still explicitly invalidates the grid. A full
predicted footprint outside map bounds or a query-budget violation also stops /
rejects the path. Unknown cells inside the map keep the policy explained above.
An empty classified cloud is legitimate obstacle evidence with no occupied
cells. Existing +3 m stop buffer, 0.3 s clear hold and 1 m release margin remain.

## Window configuration

Edit `config/nonground_obstacle_grid.yaml` and restart planning:

```yaml
forward_distance: 30.0
rear_distance: 3.0
left_distance: 15.0
right_distance: 15.0
z_offset: 0.0
```

Distances are in metres from the input `base_link` origin along its horizontal
heading (X forward, Y left). These replace the old symmetric `half_extent`
setting. Each distance must be positive and at most 60 m; the resulting map must
also fit `max_grid_cells`. The two-point threshold, whole-Z vehicle mask,
near-ground override and segmentation radius are unchanged. The smaller map
reduces cell allocation/clearing, message size and consumer map validation work;
it does not reduce Patchwork's segmentation range or guarantee a CPU percentage.
The latest side reduction halves grid cells approximately; footprint-query work
still depends on the checked footprint and path length. Side returns outside
+/-15 m are intentionally cropped, not treated as a perception failure. Sharp
turns whose checked footprints leave that rectangle remain invalid.

The padded current footprint and all checked future footprints must still fit
inside the grid. A path that turns back behind the rear boundary is rejected;
reverse travel needs a larger rear distance. Cropped or unknown areas must not
be interpreted as proven free space. Both consumers use the grid origin's yaw,
so their map-frame paths continue to match this vehicle-aligned window without
resampling the grid or changing path topics.

## Launch selection

`launch/obstacle_grid.launch` owns segmentation and grid generation. Main planning
starts it independently of `rollout_preview`; disabling preview does **not** remove
active collision perception. A standalone rollout launch starts its own pipeline
by default. If main planning already provides the grid, use:

```bash
roslaunch karcher_local_planner rollout_preview.launch start_grid_pipeline:=false
```

For comparison, explicit source selection applies to both consumers in main
planning (restart between configurations):

```bash
# Previous bounding-box-only pipeline; starts the legacy detector.
roslaunch ~/launch/5_planning.launch obstacle_source:=boxes
# Require both inputs and reject either grid or box intersections.
roslaunch ~/launch/5_planning.launch obstacle_source:=both
```

Legacy `rollout_obstacle_grid:=false` also defaults main planning to boxes unless
`obstacle_source` is explicitly supplied. `start_legacy_detector:=true` may be used
in grid mode only to compare box outputs; boxes do not affect grid-mode decisions.
`start_patchwork:=false` reuses an existing compatible merged Patchwork provider.
Standalone `collision.launch` defaults to boxes for compatibility; select grid
explicitly and provide the shared grid pipeline when using it alone.

## Build and delivery

Build targets are `collision_detector`, `rollout_replanner` and
`nonground_obstacle_grid`; Patchwork's `sensor_preview` is also rebuilt for the
outer-ring guard. Source/config backups, isolated build artifacts and logs for
this delivery are under:
`/home/paper/interaction/.runtime/shared-grid-collision-30m-update`.
No ROS master, runtime test nodes, replay, live parameter updates or node restarts
are performed by this installation. Vehicle operation is left to the operator.

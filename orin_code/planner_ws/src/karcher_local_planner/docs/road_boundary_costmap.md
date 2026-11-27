# Road boundary in the local obstacle grid

Start planning as usual: `bash ~/5_planning.bash`. No additional node or launch command is required. The existing grid launch loads the boundary configuration before collision detection and rollout planning start.

## RViz

Use fixed frame `map` and add a **Map** display:

- `/local_obstacles/grid`: combined LiDAR obstacles **and road boundary**. Existing displays of this topic automatically show the boundary.
- `/local_obstacles/boundary_grid`: boundary only; useful for distinguishing mapped edges from live LiDAR obstacles. Use color scheme `costmap` to show occupied cells clearly. The supplied `rviz/obstacle_grid.rviz` includes this as an optional display.

Both maps use the same 0.10 m grid, moving window, yaw and base_link display height. Configured coverage is 22.5 m forward, 2.25 m rearward and 8.4375 m to each side of base_link. The raw boundary cloud remains `/Road_Boundary`. RViz displays only the boundary section inside the current local window.

## Configuration

Edit `config/nonground_obstacle_grid.yaml`, then restart planning:

```yaml
use_road_boundary: true
road_boundary_topic: /Road_Boundary
road_boundary_buffer: 0.10  # metres around each XY point, before grid discretization
```

`/Road_Boundary` must be a nonempty `sensor_msgs/PointCloud2` in `map`, with FLOAT32 x/y fields. The observed publisher is latched. Z and RGB are ignored: a road edge is a 2D constraint at any height. One boundary point is sufficient to occupy a cell; the LiDAR points-per-cell rule, obstacle-height ceiling, self-mask and forced-ground filters do not apply. Cells intersecting each buffered point are marked occupied, so discretization adds some conservative clearance beyond the configured buffer. Existing vehicle footprint padding also remains.

A valid LiDAR grid is required. With `use_road_boundary: true` but **no connected
`/Road_Boundary` publisher**, the node publishes a valid LiDAR-only grid, an empty
boundary-only grid, and an atomic layers snapshot with `boundary_enabled=false`.
The collision detector and rollout planner accept that snapshot without waiting
for a boundary map. LiDAR obstacles and their validation remain active.

Publisher connectivity is checked on cloud updates and every 0.1 s using a wall
timer. If a boundary publisher disconnects, its cached map is removed and the
cached LiDAR grid is republished without those cells. When a publisher connects,
a valid nonempty boundary cloud is required before using its mapped boundary;
valid updates apply immediately, including when the next LiDAR update is delayed.
Both consumers keep the atomic layers subscription throughout these transitions,
so a boundary can return without restarting them. The normal launch is unchanged.

This is a publisher-connection check, **not a message freshness timeout**. A
connected latched publisher can send the map once and retain it indefinitely.
An explicitly malformed boundary update from a connected publisher still sets
`/local_obstacles/valid=false` until a valid replacement arrives or the publisher
disconnects. Missing/invalid LiDAR input is not made valid by this fallback.
Setting `use_road_boundary: false` continues to disable the feature entirely;
restart the whole planning launch when changing that configuration flag.

`/local_obstacles/status` reports `road_boundary_configured`,
`road_boundary_connected`, `road_boundary_enabled` and `boundary_mode`.
`boundary_mode=lidar_only` and `road_boundary_enabled=0` identify the fallback.
RViz `/local_obstacles/grid` then shows LiDAR obstacles only, and
`/local_obstacles/boundary_grid` has no occupied boundary cells.

## Planning and stopping

- Rollout checks use the existing paired-axle footprint. Boundary checks include the starting footprint and the first 5 m; only ordinary LiDAR obstacles retain the configured near-field exemption.
- Retained/committed paths check the remaining route and current vehicle footprint; already-traversed route sections do not invalidate a plan when a boundary map changes behind the vehicle.
- Invalid candidates show `road boundary` in the rollout marker labels, with a blocking cell and footprint.
- Active collision checking uses the same paired-axle body orientation as rollout validation, with the ego checker's existing footprint padding and braking-distance settings. A boundary inside the stop/release region produces an obstacle stop, which can be bypassed only by an authorized held-A override. `/collision_detector/status` reports `boundary_stop=1` and the reason `road boundary`; the safety status uses `healthy=true, obstacle_stop=true` for a valid boundary contact. Genuine input, TF, route and prediction faults retain `healthy=false` and remain non-overridable.
- Holding joystick A can bypass ordinary LiDAR and mapped road-boundary stops at the existing 1.75 m/s cap, including a boundary-only held committed route after full geometry validation. Normal rollout selection still rejects boundary-crossing candidates. After a boundary stop, the existing stable-clear hold must finish before normal drive permission returns. Controller gains, braking settings, joystick B, station logic and vehicle dimensions are unchanged.

The internal `/local_obstacles/layers` topic (`karcher_local_planner/ObstacleGridLayers`) sends combined and boundary-only maps in one atomic snapshot. This prevents topic arrival order from classifying a mapped boundary as a different layer or an input fault. Both consumers retain normal `/local_obstacles/grid` subscription behavior when the boundary feature is disabled in configuration. With the feature configured but no publisher connected, they stay on `/local_obstacles/layers` and honor its inactive boundary flag.

A point cloud has no polygon topology or navigable-side label: this implementation treats the marked points as a wall, without filling one side or joining separate cloud sections. A complete, correctly aligned boundary is needed; starting outside it does not automatically identify the vehicle as outside.

## Validation status

The grid builder, collision detector, rollout replanner and message bindings were compiled offline. Configuration and installed artifacts were checked statically. No ROS master, vehicle nodes, publishers or runtime tests were started; vehicle validation is left to the operator.

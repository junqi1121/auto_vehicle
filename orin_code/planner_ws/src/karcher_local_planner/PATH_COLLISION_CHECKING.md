# Collision checking along the tracker route

The existing `collision_detector` executable follows the tracker route in every
vehicle mode, including manual/joystick mode, so collision checking and RViz
can be debugged without enabling autonomous driving. It does not subscribe
to `/mode_state`; mode changes do not reset its progress or obstacle hold.
Vehicle command selection remains with the existing control mux. Restart the
planning launch to load the new executable and launch parameters; the normal
`5_planning.bash` entry point is unchanged.
This change checks for collisions; it does not generate an avoidance route.

The planning launch disables the optional DT warning input by default
(`dt_collision_enabled=false`), so D&T remains available for visualization while
the original collision checks produce `/collision_data` and
`/collision_detector/safety_status`. See
[the optional DT interface](docs/dt_collision_interface.md) for configuration
and manual verification.

## Inputs and output

| Topic | Use |
|---|---|
| `/path_tracker/planning/active_path` | Selected tracker route in the main launch, `nav_msgs/Path` |
| `/path_tracker/planning/global_path` | Matching extension; standalone mode can also allow fallback |
| `/odom` | Vehicle speed and pose-update trigger |
| TF `map -> front_link` | Current vehicle pose, matching the tracker reference |
| `/local_obstacles/grid` + `/local_obstacles/valid` | Shared nonground occupancy grid and explicit validity (main default; no age expiry) |
| `/obstacle_detector/objects` | `jsk_recognition_msgs/BoundingBoxArray`, optional boxes/both mode only |
| `/cmd_ll_ctrl_raw` | Steering prediction only when `follow_tracker_path=false` |
| `/collision_data` | Existing `std_msgs/Int16`: 7 clear, 3 slow, 0/1 stop |
| `/collision_detector/status` | Readable decision reason, contact/stop/release distances, hold timer and input-fault information |

Main planning selects `obstacle_source=grid`: the grid drives active stopping and
slowing without subscribing to or requiring bounding boxes. See
[NONGROUND_GRID_PREVIEW.md](NONGROUND_GRID_PREVIEW.md) for the 30 m segmentation
range, shared startup and RViz map. The current grid uses 0.20 m cells and
at least 8 filtered points per cell in one cloud. Missing or explicitly invalid
grid data and footprints outside map bounds cause stop code 1. The last valid
grid remains usable without header-age, receipt-age or validity-heartbeat expiry.
There is no automatic fallback. `obstacle_source=boxes` explicitly restores the
old input; `both` requires both and rejects intersections with either.

In boxes/both mode, boxes are transformed into `map` when needed. Invalid or stale geometry is
treated as unavailable data, rather than an empty scene. The current box
messages do not provide obstacle velocities, so detected obstacles retain
the existing static classification (stop code 1).

## Prediction

`follow_tracker_path=true` is the default regardless of vehicle mode. To
explicitly use the steering predictor instead, set this argument to `false`
in `launch/collision.launch` and restart. In either setting, the detector
continues publishing collision decisions and drawings in manual mode. Route
prediction still requires fresh pose, obstacle and matching path data; an
unavailable route produces a stop status and clears invalid prediction
drawings. This status does not select autonomous vehicle control.

The main launch requires a valid selected local path and does not fall back to
the original global path when that selected path is empty. Standalone collision
launch defaults are described in PATH_SELECTION.md. Finite selected paths are
checked to their end and extended only where their tail matches the global route.

The checker first includes the vehicle's actual footprint, then the swept
transition onto the route, then footprints along the route. It projects
onto path segments using position and heading, and remembers global-route
progress to restrict matching at crossings. The local route is preferred.
An extension requires a matching fresh global route. In the main launch's
selected-path mode, a finite local path may also be checked to its own end
without extension. No straight-line route is invented beyond an endpoint.
The tracker and manager remain responsible for path-end braking or handover.
The active path is now a bounded working window derived from the selected full
global /path_plan geometry; it is not taken from newly generated rollout previews.

Footprints retain the configured vehicle dimensions, front/rear offsets and
safety margins. Samples have at most `path_sample_distance` translation and
approximately 0.05 radians of heading change in boxes mode. Grid mode clamps
translation to at most 0.15 m and heading steps to 0.025 radians. Original closely spaced path
vertices are retained. This is discrete collision checking, not an exact
continuous swept-volume solver. Excessive sampling requirements cause a stop.

The earliest intersecting footprint determines the decision. Its distance
along the checked route is compared with a speed-dependent stop threshold.
Current odometry speed is the only moving-speed input; no encounter speed or
past contact distance is retained to enlarge the envelope.

```text
v = abs(current /odom horizontal velocity)
distance_speed = speed_threshold + speed_distance_gain * max(0, v - speed_threshold)
stop distance = distance_speed * collision_time_threshold + front_stop_buffer
preview distance = max(min_preview_distance,
                       distance_speed * lookahead_time + front_stop_buffer)
release distance = min(preview distance, stop distance + stop_release_margin)
```

`speed_distance_gain: 0.5` halves only growth above the existing 0.5 m/s floor.
The floor defines a static minimum envelope; it is not a retained vehicle speed.
With the existing 5 s lookahead, 3 s stop time and 3 m buffer, the low-speed
preview stays 5.5 m and the stop region stays 4.5 m. At 2 m/s, the preview is
9.25 m and the stop region 6.75 m, compared with 13 m and 9 m under the previous
current-speed formula. These are travel distances along the predicted front-axle
route, before padded-footprint contact, not the distance from the physical bumper.
The vehicle body itself is not halved. The green corridor and cyan checked
footprints share the same shortened forward path. Setting the gain to 1.0
restores the original speed-growth formula, without historical-speed retention.

A latched stop still has a bounded 1 m release margin and requires 0.3 s of
continuous clear evidence. A new near collision resets the clear timer.
Neither hysteresis nor a previous high speed may extend the current preview.
As requested, slowing can now shrink the envelope enough to release a more
distant obstruction; this removes the previous distance-retention protection
against repeated stop/go at the range boundary. The clear-time hold remains.
Unavailable/stale input still publishes stop code 1, clears invalid drawings
and interrupts the clear timer. No input watchdog or grid collision check is
bypassed. Steering fallback uses a minimum speed for numerical curve sampling
only; its total checked distance uses the same envelope formula above.

## Tuning

Edit `launch/collision.launch`, then restart the collision detector. These
parameters are read at startup; this node does not use dynamic reconfigure.

| Parameter | Default | Meaning |
|---|---:|---|
| `follow_tracker_path` | true | Route prediction in all vehicle modes; false selects steering prediction |
| `lookahead_time` | 5.0 s | Preview speed coefficient before applying the gain |
| `speed_distance_gain` | 0.5 | Growth above the speed floor; (0, 1], 1 restores unscaled growth |
| `collision_time_threshold` | 3.0 s | Stop instead of slow within this estimated time |
| `front_stop_buffer` | 3.0 m | Extra route distance before first footprint contact; added to stop and normal preview distances |
| `path_sample_distance` | 0.2 m | Maximum translation between footprint samples; allowed 0.02–0.5 m |
| `min_preview_distance` | 3.0 m | Minimum forward checking distance |
| `clear_hold_time` | 0.3 s | Continuous clear time before releasing an obstacle stop |
| `stop_release_margin` | 1.0 m | Stop-release hysteresis beyond the current stop threshold, bounded by current preview |
| `max_path_deviation` | 2.0 m | Maximum distance for accepting a route match; does not widen the collision box |
| `progress_search_distance` | 30.0 m | Forward global-route matching window after initial matching |
| `path_timeout` | 1.5 s | Route receive/header-age limit; the current publisher runs at 2 Hz |
| `odom_timeout` | 0.5 s | Odometry receive/header-age limit |
| `obstacles_timeout` | 1.0 s | Box receive/header-age limit in boxes/both mode |
| `obstacle_source` | grid in main; boxes standalone | grid, boxes or both |
| `steering_timeout` | 0.5 s | Steering receive-age limit when `follow_tracker_path=false` |
| `tf_timeout` | 1.0 s | Pose/transform age limit |

For non-grid inputs, receipts use a monotonic clock and nonzero stamps have to be fresh;
messages stamped over 0.1 seconds into the future are rejected. Unstamped
messages use receive age. Geometry is checked in `map`; path orientations
are derived from path direction rather than recorded roll/pitch.

The body dimensions now match the reported vehicle: length 3.35 m and width
1.35 m. Wheelbase 2.9 m, side/front margin 0.2 m and rear margin 0.15 m remain.
Changing those parameters changes both collision footprints and the new
footprint outlines. `/ego_box` now follows configured vehicle dimensions.

## RViz

Use Fixed Frame `map`.

To diagnose repeated stop/go, also inspect:

```bash
rostopic echo /collision_detector/status
rostopic echo /collision_data
rostopic echo /speed_limit
```

`holding stop; waiting for stable clear region` identifies release debounce.
The status includes `clear_seconds`, `clear_required_s`, `contact_distance_m`,
`stop_threshold_m`, `release_threshold_m`, current measured `prediction_speed_mps`,
`speed_distance_gain`, `speed_floor_mps` and obstacle count.
An absent contact is -1; unavailable prediction metrics on an input fault are
also -1. Input faults and invalid paths have separate reason text. This
distinguishes perception/hold chatter from tracker or brake behaviour without
changing the vehicle's command topics. The tracker may also brake when the
manager's chosen path is empty; inspect `/path_tracker/path_status` then.

- Add **Map**: `/local_obstacles/grid` for the shared occupied cells.
- Add **MarkerArray**: `/collision_detector/prediction_markers`.
  Cyan outlines show the exact sampled checking footprints and centre path.
  The first contacting footprint is yellow for slow and red for stop.
  An orange cell outline identifies the blocking grid cell.
  Markers expire after 0.5 seconds without an update.
- The `virtual_bumper` namespace in the existing prediction MarkerArray draws
  an opaque green outline, width `bumper_line_width: 0.12` m and height
  `bumper_height_offset: 0.15` m above current vehicle-origin altitude. Those
  parameters change drawing only, not collision width/length/range.
- The existing **Polygon** topic `/virtual_bumper_rviz` follows the predicted
  path as a corridor overview. The footprint outlines show the full front
  and rear overhang used by collision checks.
- `/ego_box` is the single vehicle box. Collision-stop codes 0/1 remain red;
  active replanning turns it green when collision state is clear/slow. Otherwise
  clear is blue, slowdown yellow and unknown grey. Replanning activity is read
  from `/replan_manager/replan_active` and must be fresh within 1 s for green.
  This marker-only input does not change collision decisions or speed limits.

## Build and validation

Source changes are in `src/collision_detector.cpp`,
`src/path_collision_prediction.cpp` and the corresponding header. CMake and
the package manifest declare the TF2, JSK and visualization dependencies.
The `collision_detector` target is compiled without starting a ROS master,
ROS node, vehicle command, or test suite. Vehicle verification is left to
the operator, as requested.

Original files, the previous executable, review diffs and build logs are
stored in `/home/paper/interaction/.runtime/path-following-collision-update`.

## Geometry review (reported vehicle: 1.35 m wide, 3.35 m long)

The collision launch and rollout YAML now both use the reported 1.35 m width
and 3.35 m length. Margins remain 0.20 m at each side and 0.15 m at the rear;
the implementation adds twice the side margin at the front. The checked
rectangle is therefore 1.75 m wide and 3.90 m long. Relative to `front_link`,
it extends 0.625 m ahead, 3.275 m behind and 0.875 m to either side.

The corresponding rollout parameters are `vehicle_width`, `vehicle_length`,
`side_margin`, `rear_margin`; collision uses `safety_margin` and
`back_safety_margin`. Both pipelines must use matching dimensions/margins.
Reducing side and rear margins to 0.10 m would produce a 1.55 x 3.65 m padded
rectangle, but that margin change has not been applied. The 2.9 m wheelbase and
symmetric overhang assumption still require physical confirmation; TF currently
puts `front_link` 2.9 m ahead of `base_link`. A total body length alone does not
establish the bumper positions relative to those frames.

The empty-road diagnostic found dense non-ground returns around 3.6-4.5 m high
in the blocking XY cell. The shared grid now excludes points above
`max_obstacle_z: 1.75` in `base_link` before occupancy counting. This uses the
base_link origin directly, not absolute map altitude or an estimated local
road height. Points at or below the ceiling remain eligible under existing
mask/range/window rules; no new lower cutoff is added. Both active collision
checks and rollout/committed-path validation consume this filtered grid.
The raw Patchwork nonground cloud still contains overhead returns; display the
grid to inspect the obstacle evidence actually used. Restart planning to load
this grid executable/configuration update.

# Rollout replanner — visualization only

The new `rollout_replanner` executable implements route-relative rollout
generation as an independent shadow node. The old dormant
`karcher_local_planner` executable and helpers remain untouched.

## Rear-origin generation and front connector

Raw rollouts now start at `robot_frame: base_link` (rear reference). At the same
TF timestamp, the planner obtains `tracking_frame: front_link`. It projects the
front axle onto each raw rollout and searches 1–4 m farther along that rollout
(`front_join_distance`, `front_join_search_distance`) for a forward joining point.
A cubic Hermite connector starts at the actual front position/body heading and
matches the forward rollout tangent. Control-point projections must be monotone
in the current vehicle-forward direction; a backward connector is rejected.
The rear portion is discarded and the forward rollout tail, including its return,
is preserved. Published candidates/selected_path start at front_link in map.

This is a geometric shortcut, not a conversion of an exact rear-axle trajectory
into front-axle states. No 2.9 m shift is applied to the whole saved route. All
collision/deviation checks and any enabled corridor check run AFTER the connector with the existing
front-relative padded footprint. Retained-path validation also continues to use
front_link, so the manager/tracker path conventions remain unchanged. A missing
forward join rejects that candidate with `no forward front_link connector`.
Original roll-in/speed/steering settings are retained; zero roll-in is not enabled.
No mandatory straight lead-in is added. Existing startup and execution selection
remain unchanged.

## Preview-corridor rejection disabled

`check_preview_corridor: false` disables `outside preview corridor` rejection
for both generated candidates and the manager validation service. The 4 m
`corridor_half_width` guide remains visible in RViz but is not an enforced road
boundary. Set the flag true and restart to restore the previous corner check.
The separate 3 m original-global-path centreline deviation limit, grid/box
obstacle checks after the configured 5 m skip, map bounds, input health and
tracking-error checks remain unchanged.

## Near-field obstacle-check skip

`collision_start_distance: 5.0` skips grid/box overlap and box-clearance scoring
for front-reference path poses less than 5 m along the rollout. At 5 m and
beyond, the full unchanged padded rectangle is checked. Later rectangles may
extend back into the nearby area; this is a path-distance skip, not a spatial
mask that removes all nearby obstacles. Candidate shape, global deviation,
dynamic-input health checks remain active throughout. The optional footprint
corridor check is disabled by default.
Selected-footprint markers begin at the same distance; the full candidate line
is still displayed. `/rollout_replanner/status` reports the configured skip.

Manager validation uses the same skip, measured from the current front-link
projection onto each submitted path. Its separate current-footprint obstacle
check is also skipped when the setting is positive, so it cannot veto the
configured relaxation. This covers candidate acceptance, splice checks,
committed-path checks and manager global-handback checks. The independent
active collision detector is unchanged and still checks its complete selected
route/current footprint. Set the parameter to 0 and restart to restore the
previous obstacle checking, including the 0.15 m retained-path overlap allowance.

## Non-ground grid addition

Main planning defaults to grid-only obstacle checks using `/local_obstacles/grid`,
generated from Patchwork++'s merged nonground cloud. Active collision checking and
committed-path validation share this input.
The last valid grid has no age-based expiry; `/local_obstacles/valid` remains an
explicit validity flag, not a heartbeat. This applies to candidate checks and
committed-path validation. Bounding boxes are subscribed and
required only in explicit `boxes` or `both` mode. The shared segmentation/grid
pipeline stays active when rollout preview is disabled; a standalone preview
starts its own pipeline by default. See [NONGROUND_GRID_PREVIEW.md](NONGROUND_GRID_PREVIEW.md) for startup,
RViz topics, vehicle-return mask, grid settings and comparison switches.
Stop a standalone Patchwork++ preview before starting the integrated launch.
The original path remains the default. The tracker now offers an execution
switch for manager decisions; see [PATH_SELECTION.md](PATH_SELECTION.md).

## Progress-triggered manager and global-path limit

The preview launch now also starts `/replan_manager`. It monitors progress,
retains a fresh post-trigger rollout and rechecks it through
`/rollout_replanner/validate_path`. Its stable /path_plan and route_state outputs are used only when tracker
path_source=1 is selected. See [REPLAN_MANAGER.md](REPLAN_MANAGER.md) for states,
RViz topics, input conditions and settings. Rollouts now additionally obey
`max_global_path_deviation: 3.0` against the original unsmoothed global path.
The smoothed-reference corridor guide remains visible; its rejection is disabled
by default with `check_preview_corridor: false`.

## Start and display

Your existing startup remains:

```bash
bash ~/5_planning.bash
```

It loads `~/launch/5_planning.launch`, which now includes
`karcher_local_planner/launch/rollout_preview.launch` by default. The actual
existing filenames use **5_planning**, not 5_planner.

In RViz set **Fixed Frame = map** and add:

| Display | Topic | Meaning |
| --- | --- | --- |
| MarkerArray | `/rollout_replanner/markers` | All candidates, labels, boundaries, selected footprints |
| Path | `/rollout_replanner/selected_path` | Selected preview trajectory; choose cyan |
| Map | `/local_obstacles/grid` | Shared non-ground obstacle evidence |
| Path | `/path_plan` | Stable full global/spliced route used with path_source=1 |
| Path | `/replan_manager/chosen_path` | Diagnostic moving window; not the route source |
| Path | `/path_tracker/planning/active_path` | Currently selected tracker input |
| Path | `/replan_manager/committed_path` | Frozen post-trigger rollout; choose magenta |
| Path | `/path_tracker/planning/global_path` | Original global route for comparison |

Marker colours: green = feasible candidate, cyan/thick = selected candidate,
red = rejected candidate, white = smoothed reference, purple = assumed corridor guide (not enforced by default),
cyan rectangles = the selected vehicle footprint including margins.
Red rectangles show each candidate's FIRST colliding vehicle footprint, and
orange rectangles show the corresponding blocking obstacle box or occupied grid cell.
Labels have 0.50 m text height and show only the reason (for example `grid
collision` or `outside preview corridor`). Detailed reasons in `/rollout_replanner/status`
retain offsets, distance along the candidate (`s`), box array index and its centre in `map`.
The box index identifies the current array entry, not a persistent object ID.

Inspect the preview status:

```bash
source ~/planner_ws/devel/setup.bash
rostopic echo /rollout_replanner/status
rostopic echo /rollout_replanner/valid
```

`valid=true` only means the preview found a candidate satisfying its configured
checks. The tracker does not consume this Bool directly. When manager execution
is selected, the manager requires feasible post-trigger paths and successful
current validation; a missing/stale/held route decision or mismatched full route
causes the tracker to brake.
Stale/missing inputs publish an empty preview path and `valid=false` and clear
previous markers. Marker lifetime also prevents an exited node leaving old
candidate lines displayed indefinitely. Status includes selection, offset,
cost, and planning compute time (excluding marker publication/serialization).
When all candidates fail, status includes every candidate's rejection reason.
A collision at `s=0` is overlap with the actual starting vehicle footprint;
check the orange box for self returns, false detections, frame alignment or a
real nearby object. A larger `s` means overlap farther along the preview,
possibly after the alternatives return to the same reference route. A clear
area immediately ahead does not imply the full candidate horizon (15 m normally,
up to 25 m for an extended bypass) is clear.
Hard turning-radius invalidation is disabled by default with
`check_turning_radius: false`, for both generated candidates and the same
validator used for committed paths/global handback. Curvature still contributes
to selection cost and nominal steering still sizes departure/return lengths.
Duplicate/near-zero segments, collision, optional corridor, global-route bounds and
freshness checks remain. This change does not increase tracker steering limits.

To run the planning launch without the extra preview CPU load:

```bash
source ~/planner_ws/devel/setup.bash
roslaunch ~/launch/5_planning.launch rollout_preview:=false
```

Or, if planning is already running with preview disabled, start just the node:

```bash
roslaunch karcher_local_planner rollout_preview.launch
```

Start only one instance of the preview node.

## Interfaces and isolation

Inputs:

| Input | Type | Use |
| --- | --- | --- |
| `/path_tracker/planning/global_path` | `nav_msgs/Path` | Full saved reference route |
| `/obstacle_detector/objects` | `jsk_recognition_msgs/BoundingBoxArray` | Only required in boxes/both mode |
| `/odom` | `nav_msgs/Odometry` | Planar speed and freshness |
| `/local_obstacles/grid` | `nav_msgs/OccupancyGrid` | Default full-footprint collision checks |
| TF `map -> base_link` | TF | Raw rollout origin and heading |
| TF `map -> front_link` | TF | Front connector origin and retained-path validation |

Obstacle poses are transformed from their declared frames to `map`. Latest
fresh TF is used, matching the current collision-detector convention; there
is no motion compensation for moving objects. A fresh empty box array is a
valid clear observation, whereas missing/stale detections invalidate preview.

The global route is cached without age-based expiry. Old route header
timestamps or a silent route publisher do not disable planning or retained-path
validation. Missing/invalid routes still block use, and new route geometry is
processed normally. The removed `route_timeout` setting is no longer used.
Selected obstacle sources, odometry and TF retain their freshness checks. The
manager likewise caches the original local path without age-based expiry;
new post-trigger rollout candidates must still be fresh.

The rollout publishers are private `~selected_path`, `~markers`, `~valid`,
`~status` and `~inputs_ready`. The last is a data-readiness heartbeat separate
from candidate feasibility; the manager uses it to pause on stale inputs.
There is no command publisher, speed-limit publisher, collision-state
publisher, control-enabling parameter, or automatic fallback into control.

The current path publisher still owns `/path_tracker/planning/local_path`.
The tracker now defaults to the original full GLOBAL route, not the local window. In the main planning launch, the
collision detector consumes the tracker's `/path_tracker/planning/active_path`
and cannot fall back globally if that selected path is empty. Tracker dynamic
reconfigure `path_source=1` selects the fixed /path_plan plus matching RouteState
for vehicle execution. The legacy local window is no longer a tracker/manager input.
Preview stays active in manual mode as well as auto mode.

## Generation, selection and tuning

Edit `config/rollout_preview.yaml` and restart the preview node to apply edits.

Defaults: **7 candidates**, 0.75 m lateral spacing (offsets -2.25, -1.5, -0.75,
0, +0.75, +1.5, +2.25 m), a normal 15 m reference horizon with automatic extension
up to 25 m, 0.2 m point spacing and 5 Hz planning. Each candidate starts at the current front-axle
pose, transitions smoothly to an offset over at least 2 m, holds that offset
for 0.5 m, then returns towards the reference over at least 6 m. Departure distance is
also at least speed * 2 seconds. There is no fixed initial straight segment;
the transition starts immediately. `early_lateral_response: true` selects a
cubic Hermite transition that builds lateral displacement sooner than the old
quintic profile. Position and heading slope match at the transition ends;
curvature can change at the joins. Set the flag false to restore the quintic
profile with zero endpoint second derivatives. Actual curvature contributes
to costs; exceeding the nominal turning radius no longer invalidates a path
unless the optional check is explicitly re-enabled.
To avoid making every offset too sharp, the entry is also at least
`sqrt(6 * abs(target_offset - current_lateral_offset) / curvature_limit)`.
This is a lateral-displacement allowance, not a substitute for checking the
actual path curvature, heading or collisions. On a straight route with an
aligned, centred vehicle, the +/-0.75 m paths use about 5.1 m and the +/-1.5 m
paths about 7.2 m with the default geometry. The return distance also uses
`max(return_distance, sqrt(6 * abs(offset) / curvature_limit))`.
Each bypass now receives enough reference-route distance for its computed
entry, plateau, return and `rejoin_tail_distance` (default 1 m on the reference
after the return). Its reference horizon is:

```text
required = entry + hold_distance + return + rejoin_tail_distance
requested = max(horizon, required)
available = min(requested, max_horizon, remaining_reference_route)
```

The departure/return shapes are unchanged; they are not compressed to fit 15 m.
On a straight route with an aligned, centred vehicle at low speed, the +/-1.5 m
candidates use about 15.95 m including the tail, and the +/-2.25 m candidates
about 19.20 m. The centre and +/-0.75 m candidates normally stay at 15 m. An
off-centre starting pose or higher speed can require a longer entry. Extension
is bounded by `max_horizon: 25.0`; a true route endpoint or the ceiling can still
produce `insufficient bypass/return distance`, with required, maximum and remaining
distances in status. Nothing invents a global-route continuation.

Every sample of the full extended geometry is subject to the existing grid,
box (when enabled), optional corridor, original-global-path deviation and
freshness checks before selection. Hard curvature rejection is optional and
disabled by default. The 30 m Patchwork range and rolling map
bounds are unchanged. A 25 m reference-distance ceiling leaves nominal room for
the forward vehicle footprint on a straight route; it does not prove observation
coverage. A footprint outside the actual map still rejects the candidate.
The assumed footprint corridor is currently 4 m on either side of the smoothed
reference. Extension alone does not guarantee collision clearance for all seven
routes. Corridor rejection is now disabled by `check_preview_corridor: false`;
obstacle checks remain independent of both corridor and radius options.

The manager accepts a validated bypass/connector and appends the unchanged
global continuation into a frozen full /path_plan. Its diagnostic chosen_path
and the tracker active_path remain bounded forward windows derived from that
fixed geometry. See REPLAN_MANAGER.md for splicing and handshake details.
The validator length budget uses `2 * max_horizon`, and manager
`max_replan_path_length: 50.0` matches that physical path-length allowance.
Neither budget is a statement of sensing range. Reference/corridor markers extend
to the longest generated candidate. Status adds `base_horizon_m`, `max_horizon_m`,
per-offset `horizons_m` and, when selected, `selected_horizon_m`.

A short plateau can still be inadequate for a long obstacle; full-footprint
checking rejects that geometry. The centre candidate returns an off-route vehicle
smoothly to the reference. All existing rejoin position/heading requirements
remain in force.

The full reference is resampled and smoothed with 30 bounded iterations;
unchanged repeated route messages reuse that geometry. White shows the actual
smoothed reference being used. All generated geometry is validated after
generation; there is no later unchecked smoothing or retained old path tail.
Projection uses vector segments, handles vertical segments, and tracks route
progress in a local search window. On a large localization jump, restart the
preview node to reacquire route progress.

Candidate checks include:

- Finite, valid routes and fresh dynamic inputs/TF; no silent interpretation of an unknown frame.
- Centreline deviation <=3 m from the original global polyline, including a conservative sampling allowance.
- Full padded footprint for obstacle checks after `collision_start_distance` (5 m); geometry checks (and corridor checks when enabled) still include the start.
- Rectangle overlap against oriented obstacle boxes in boxes/both mode, with spatial culling.
- Full-footprint overlap with marked grid cells, using acquisition-time coordinates.
- Swept poses with <=0.15 m translation and <=0.025 rad heading steps.
- Optional footprint-corner corridor check (`check_preview_corridor: false` by default).
- Optional hard curvature bound only when `check_turning_radius=true`;
  disabled by default for both new and retained paths. Curvature costs remain.

The padded rectangle matches the active collision detector: 0.625 m ahead of
`front_link`, 3.275 m behind it, 0.875 m on each side. The body is 3.35 m long
and 1.35 m wide; existing margins are unchanged. Maximum road-wheel angle
defaults to 30 degrees; confirm that assumption against the physical vehicle.
Path positions contain planar geometry (z=0), never encoded speeds, and each
path and pose has a `map` frame, current stamp, and yaw-only quaternion.

`check_turning_radius: false` removes rejection for exceeding the nominal
steering-based curvature bound. The same evaluator is used for selection and
retained-path validation, so the manager cannot reject an accepted path solely
for turning radius on its next validation. `curvature_tolerance: 0.20` is used
only if the optional hard check is re-enabled. Invalid/duplicate geometry still
rejects; translation and heading sweeps are unchanged.

Generation still sizes transition lengths from the nominal 30 degree / 2.9 m
limit and keeps the existing insufficient-distance check. The tracker steering
cap stays 30 degrees. A geometrically collision-free candidate may therefore
still exceed the actual vehicle's tracking capability. Status always reports
`turning_radius_check=disabled/enabled`; `accepted_curvature_limit` appears only
when the hard limit is enabled. No controller or smoother is changed.


With `prefer_centre_path: true` (the default), selection first chooses the
zero-offset middle candidate whenever it passes all enabled feasibility checks. This preference overrides both cost differences and
previous side-path persistence. If the middle path is blocked or infeasible,
the remaining feasible candidates are ranked by centre offset, change from
the previous offset, curvature and obstacle clearance. Among those fallback
choices, a switch margin retains the previous candidate unless another is
sufficiently better. A blocked previous candidate is rejected immediately.
When the middle candidate becomes feasible again, it is preferred on the next
planning cycle; the departure/return generation still starts at the current
vehicle pose. Status reports `centre path preferred` for that selection.
Set `prefer_centre_path: false` to restore cost-based selection for every
candidate. Useful tuning parameters:

| Parameter | Effect |
| --- | --- |
| `candidate_count`, `lateral_spacing` | Number of alternatives and maximum lateral excursion |
| `horizon`, `max_horizon` | Normal reference distance and hard per-candidate extension ceiling |
| `rejoin_tail_distance` | Checked reference-route distance after a bypass returns; default 1 m |
| `roll_in_distance`, `return_distance` | Longer distances make departure/return gentler |
| `hold_distance` | Distance spent alongside the reference before returning |
| `early_lateral_response` | True selects earlier cubic lateral response; false restores quintic |
| `check_preview_corridor` | Enable assumed-corridor rejection; false by default |
| `corridor_half_width` | Visual guide width, also used if corridor rejection is enabled |
| `prefer_centre_path` | Choose the feasible zero-offset candidate first; default true |
| `centre_weight` | Centre-offset cost when comparing fallback candidates or preference is disabled |
| `transition_weight`, `switch_cost_margin` | Resistance to changing selected offset |
| `check_turning_radius` | Hard radius rejection for new/retained paths; default false |
| `curvature_tolerance` | Fractional margin only if hard radius checking is enabled |
| `curvature_weight` | Preference for smoother candidates |
| `clearance_weight` | Preference for more space from detected boxes in boxes/both mode; grid mode uses hard collision rejection |
| `planning_frequency` | Compute frequency; defaults to 5 Hz, maximum 10 Hz |

The 4 m corridor half-width is an assumed preview setting, NOT detected
drivable space. It does not identify curbs, grass, road edges or small objects
discarded by perception. All boxes are treated as stationary. If no complete
candidate passes, the preview path is empty; it never publishes an unchecked
original-route fallback. Actual CPU use needs observing on the vehicle.

## Optional control integration

Use the explicit tracker `path_source` switch described in PATH_SELECTION.md.
It adapts manager paths to metric lookahead and endpoint handling and connects
collision prediction to the selected path. The live rollout output is not
tracked directly; the manager commits a newly feasible post-trigger rollout.
Road/corridor assumptions, sensor limitations and steering-model assumptions
still require verification on the vehicle.

## Build

Only the new target needs building after configuring the planner workspace:

```bash
cd ~/planner_ws
catkin_make --only-pkg-with-deps karcher_local_planner --make-args rollout_replanner -j2
```

This delivery was built in an isolated directory under
`/home/paper/interaction/.runtime/rollout-preview-update`, then its new binary
was copied into the existing workspace's devel package executable directory.
No ROS master, vehicle node, rosbag replay, or runtime tests were started.
# Hold-A route selection

Hold-A still requests at most 1.75 m/s and bypasses obstacle stops only. With
tracker `path_source=0`, it follows the original global route. With
`path_source=1` and an active REPLAN commitment, it follows the frozen
`/path_plan`, including a hold explicitly authorised as obstacle-related. Waiting
without a commitment uses the global reference. An invalid active commitment
blocks the override and requests braking with the last steering command held;
it does not switch steering to global while A is held.

Steering and `/path_tracker/planning/active_path` use the same override route.
The manager retains its commitment and advances route progress while holding A,
but suspends stall timers, candidate acceptance and hand-back until release.
Voice/pose stops, localisation/feedback/input faults, route end protections and
the existing release-to-arm joystick behaviour remain in place.

`/force_forward/status` identifies the selected route; the actual steering
window is visible on `/path_tracker/steering_path`. Releasing A restores normal
obstacle-speed handling and manager progress monitoring. No controller gains or
vehicle geometry were changed.

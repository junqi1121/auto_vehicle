# Global and managed stable-route tracking

The existing tracker selection remains dynamic, with startup default 1 (replan manager):

| path_source | Geometry used |
| --- | --- |
| 0 | Original full `/path_tracker/planning/global_path` |
| 1 | Manager's latched full `/path_plan`, authorized by matching fresh `/replan_manager/route_state` |

In mode 1, normal tracking is still global. On a progress trigger the manager
accepts one feasible post-trigger bypass, validates its join and installs a
stable route containing that bypass plus the original global continuation.
Subsequent previews cannot overwrite it. The original global topic/file is
unchanged. See REPLAN_MANAGER.md for commitment, hold and handback rules.

Startup remains:

```bash
bash ~/5_planning.bash
```

Use rqt_reconfigure at `/path_tracker/path_tracker_node` or:

```bash
rosrun dynamic_reconfigure dynparam set /path_tracker/path_tracker_node path_source 1
# Direct original global tracking:
rosrun dynamic_reconfigure dynparam set /path_tracker/path_tracker_node path_source 0
```

The tracker no longer subscribes to `/path_tracker/planning/local_path` or uses
its 10-rear-waypoint indexing assumption. That legacy publisher remains available
for other tools. The tracker caches full route geometry, anchors a newly managed
route to its matched manager arc progress, then searches a bounded forward
section and maintains monotonic progress. Repeated unchanged global publications
do not reset this progress. The first direct-global association uses current
position/heading; subsequent matching stays on the current route branch.

A metric steering goal uses `manager_lookahead_distance` (0.4 m) in either mode.
`forward_window_distance` (15 m) limits the derived working path for turn-speed
planning and collision prediction. Original corners are preserved in that
window. The controller does not inspect curvature across the entire global loop
or stop just because a working window has fewer than 20 points. Endpoint
braking uses distance remaining on the full selected route, not the end of the
forward window. Stanley defaults are A=0.8/K=0.17; traction PID/table logic is
unchanged.

Static geometry never expires by header age. Managed decisions must be fresh
by both receipt and header (0.75 s) and match `/path_plan.header.stamp` through
RouteState.route_stamp. Missing/mismatched decisions, hold flags, stale TF,
invalid geometry or excessive matching error brake and publish an empty active
path. A source switch requires a new decision before managed drive. The existing
collision detector uses `/path_tracker/planning/active_path`, cannot silently
fall back to an unrelated route, and keeps its own freshness/watchdog checks.

The existing /speed_limit remains an upper bound; the replanning ceiling is
1.75 m/s and collision/interaction stops still override it. Current /ego_box
shows replanning green with collision-stop red priority. Live route/hold
information is available from /path_tracker/path_status and
/replan_manager/route_state. No vehicle node or private ROS master is started
for offline build/geometry verification.

The control timer now obtains one fresh map -> front_link TF snapshot per cycle.
Route matching, goal selection and steering error use that same snapshot.
The /odom callback supplies speed feedback only. Missing/stale TF brakes and
holds the previous steering command. Lateral error is the signed XY projection
onto the goal normal; neither vehicle Z nor path Z affects it. Steering gains,
0.4 m lookahead and the existing speed controller remain unchanged.

Turn-speed estimation uses three positions at fixed XY arc distances: 1 m
before, at, and 1 m after each evaluation centre. Centres cover the working
window with at most 0.1 m spacing, including the first/last complete triplet.
Windows shorter than 2 m use the full available length for one triplet.
Interpolating along the unchanged path avoids curvature spikes caused solely
by denser waypoints at preserved corners. The existing maximum-over-preview
policy, k_gain=5, min_speed=0.5 m/s and all external speed ceilings are unchanged.

# Independent prediction collision monitor

`dt_collision_monitor` evaluates whether predicted objects overlap the vehicle
while it follows its current active path at its current measured speed. It is a
warning producer. Its application outputs are `/dt/collision_warning` and
`/dt/collision_state`; it does not publish actuator commands or change a path.
The planning and standalone collision launches now default to
`dt_collision_enabled=false`: these warnings do not influence stopping/slowing
once that configuration is loaded. The original collision checks remain active.
Detection boxes, track IDs, history and predicted-path visualization do not
require this monitor to run. Standard ROS node logging remains available.

An already-running checker retains its startup setting until the user's next
manual reload. Its existing DT input timeout restores the original collision
decision if this separate monitor stops publishing for more than 1 s.

See [the collision interface integration](../../../../planner_ws/src/karcher_local_planner/docs/dt_collision_interface.md)
for the state mapping, unavailable-input fallback, existing mode/hold-A rules,
and manual validation steps. The producer's legacy `observation_only` diagnostic
field/hardware ID describes its lack of direct actuation; it does **not** imply
that downstream consumers cannot act on its warnings.

The warning is independent of manual/autonomous mode. When the active path is
empty, stale, unavailable, or cannot be connected to the measured vehicle pose,
the monitor predicts vehicle motion from measured `/odom` body velocity and yaw
rate instead. This is a constant-body-twist approximation, including reversing;
it is not a commanded or planned route. Unavailable obstacle forecasts,
odometry, and required vehicle/tracking TF still qualify the result as unknown.

## Manual launch

The package uses the existing private Python environment and the isolated
catkin workspace. No model inference, TensorRT rebuild, or additional GPU work
is required. After building this package, start it separately from the existing
detector, tracker, and planner:

```bash
bash /home/paper/detection_tracking/scripts/start_collision_monitor.sh
```

The script requires an existing ROS master, resolves its launch configuration,
and refuses an existing `/dt/collision_monitor` node or a publisher already using
`/dt/collision_warning`. It uses `roslaunch --wait`, so it does not create a ROS
master. The launch starts only this node, with the private Python interpreter
at low CPU priority. Ctrl-C in this terminal stops only this monitor launch.

A separate configuration can be selected without editing existing launches:

```bash
bash /home/paper/detection_tracking/scripts/start_collision_monitor.sh config:=/absolute/path/monitor.yaml
```

Observe the output manually:

```bash
rostopic echo /dt/collision_warning
rostopic echo /dt/collision_state
```

No node launch, numerical test, replay, or vehicle test is performed during
implementation. Build/syntax checks do not validate warning behavior on the
vehicle.

## Inputs and warning output

| Input | Purpose |
| --- | --- |
| `/dt/tracks` | Confirmed target IDs, classes, current poses, and dimensions |
| `/dt/predictions` | Per-target future centers, absolute forecast start, and uncertainty |
| `/dt/tracks/status` | Distinguish healthy empty input from tracker failure/timeout |
| `/path_tracker/planning/active_path` | Currently executed path |
| `/odom` | Current vehicle velocity |
| TF | Vehicle geometry and coordinate alignment |

The default output is a nonlatched `diagnostic_msgs/DiagnosticArray` at 5 Hz.
The diagnostic distinguishes:

| State | Level | Meaning |
| --- | --- | --- |
| `clear` | `OK` | Valid inputs and no conflict within the reported checked horizon |
| `collision` | `WARN` | Predicted target and vehicle occupancy overlap |
| `unknown` | `STALE` | Missing/stale/incomplete inputs or insufficient coverage prevent a complete decision |

`/dt/collision_state` publishes a nonlatched `std_msgs/Int8` at the same target
frequency. It carries the application warning category (also included as
`collision_state` in the diagnostic values):

| Value | Meaning |
| --- | --- |
| `3` | Earliest predicted collision at TTC <= 2 seconds |
| `2` | Earliest predicted collision at 2 < TTC <= 3.5 seconds |
| `1` | Earliest predicted collision at 3.5 < TTC <= 5 seconds |
| `0` | No collision in the reported checked window, with complete required checks |
| `-1` | Missing/invalid inputs or incomplete evaluation prevent a clear decision |

Known conflicts take priority over other targets' incomplete checks. TTC uses
the conservative interval lower bound, so a boundary case can select the more
urgent category. `DiagnosticStatus.level` retains standard ROS semantics:
any collision is WARN (`1`), while unavailable assessment is STALE (`3`). It is
not the signed application state. Missing output is unavailable, not state 0.

The thresholds are configured by `stop_ttc_sec: 2.0`, `slow_ttc_sec: 3.5`, and
`horizon_sec: 5.0`; they must satisfy 0 < stop < slow <= horizon. Diagnostic
fields expose all three values. Halving the threshold values does not divide the
computed collision time: `ttc_sec` remains the actual geometric estimate in
seconds. The existing collision checker's own lookahead/stop settings remain
5 s / 3 s, so that original check can still request an earlier stop.

The single diagnostic is named `dt/prediction_collision`, with
`hardware_id=observation_only`. Its array header reports the evaluation timestamp
and configured world frame. `DiagnosticStatus.values` contains string-encoded
values; arrays, dictionaries, and booleans use JSON:

| Fields | Meaning |
| --- | --- |
| `state`, `collision_detected`, `reason` | `clear`/`collision`/`unknown`, `false`/`true`/`unknown`, and the assessment reason |
| `collision_state`, `collision_state_meaning` | Signed application warning category and its meaning |
| `stop_ttc_sec`, `slow_ttc_sec`, `warning_horizon_sec` | Configured warning thresholds and maximum checking window |
| `evaluation_complete`, `partial_reasons` | Whether every required check completed; a known conflict can coexist with incomplete coverage |
| `track_id`, `class_name`, `ttc_sec`, `collision_x`, `collision_y` | Earliest detected conflict, present only when a collision is reported |
| `collisions` | Every detected conflict, with `id`, `class_name`, `ttc_sec`, `collision_xy` |
| `requested_horizon_sec`, `checked_horizon_sec`, `forecast_remaining_sec` | Requested, actually evaluated, and remaining prediction coverage |
| `source_stamp`, `forecast_start`, `source_age_sec`, `forecast_age_sec` | Original acquisition/forecast timestamps and their age at assessment |
| `ego_pose_stamp`, `ego_pose_age_sec`, `ego_speed_mps` | Vehicle pose timing and constant speed used for this evaluation |
| `ego_path_source`, `ego_path_fallback_reason`, `ego_yaw_rate_rps` | `active_path` or `measured_motion`, reason for fallback, and measured angular velocity |
| `confirmed_tracks`, `checked_tracks`, `tentative_tracks_ignored` | Input and evaluation counts |
| `max_prediction_position_std_m`, `unqualified_yaw_rate_ids` | Reported forecast uncertainty and advisory angular-rate qualification |
| `observation_only`, `ego_model`, `obstacle_model`, `position_sigma_inflation`, `ttc_semantics`, `evaluation_ms` | Model limits and evaluation diagnostics |

An input failure before geometry evaluation produces a smaller `unknown`
diagnostic; collision-specific and unavailable measurement fields are omitted.
For swept intersections, `ttc_sec` is the conservative lower bound of the hit
interval, not an exact physical contact time. `collision_x/y` represents an
obstacle-center point in that interval, not a body-surface contact point.

A known conflict takes priority over incomplete checks for other targets, with
`evaluation_complete=false` and the reasons reported. `clear` describes the
reported modeled interval; it is not a driving permission. Consumers must treat
`unknown` and missing output as unavailable, never as `false`.

## Model and limitations

- Tracks and forecasts are paired by source time, frame, and ID. Forecast time
  is `forecast_start + time_from_start`; receiving a forecast does not restart
  its horizon or compensate its age a second time.
- The common world frame defaults to `odom`. Vehicle geometry uses the actual
  front/rear transforms and configured body dimensions. TF and inputs are read
  only; this node never broadcasts TF. Alignment-jump checks compare fixed
  source/path frames with the evaluation frame; they do not detect every
  possible odom-relative vehicle-pose discontinuity.
- The vehicle follows the current path at its current measured speed. A
  stationary vehicle remains stationary. Starting acceleration, braking, and
  future speed commands are outside this minimal model. The same measured speed
  is used to advance from the TF pose timestamp to the assessment timestamp.
- The path refers to the front axle; body heading is reconstructed from a
  paired-axle trail rather than equated to the path tangent. The vehicle starts
  at its measured pose and may use a bounded forward connector to the path
  (at most 2 m, 0.8 rad heading difference, default 0.5 m join lookahead).
  This connector is a local geometric approximation. An ambiguous nearby path
  branch or exhausted path prevents a complete `clear` result.
- The nominal horizon is five seconds (51 obstacle samples at 0.1-second
  spacing); ego integration uses at most 0.1-second
  time steps and 0.1-metre spatial steps, retaining path corners. Incoming
  forecast sample gaps must not exceed 0.1 seconds. Relative swept occupancy
  between samples is checked to reduce missed crossings.
- Occupancy is planar XY; vertical separation is not modeled.
- Each target uses a circle of half its box diagonal plus 0.2 m configurable
  padding. This covers uncertain box orientation but can overestimate occupancy
  for long trucks and buses. The default does not inflate this circle using
  forecast standard deviation; uncertainty is reported for manual assessment.
- A confirmed target without a usable forecast prevents a complete `clear`
  result. Missing required TF, unhealthy tracker status, stale odometry, and
  insufficient forecast coverage are reported rather than treated as empty
  space. Path failure selects measured-motion prediction; exhaustion of an
  otherwise valid path still reports partial path coverage.
- A detected collision reports `level=1` even if other targets cannot be fully
  checked. The tracker producer's prediction horizon and sampling bounds are
  configured for five seconds. The monitor publishes warnings only; the existing
  collision checker can act on them through the interface described above.
  The tracker projects with half the estimated obstacle yaw rate; the monitor
  consumes those positions directly and does not halve angular velocity again.
  Ego path geometry and measured ego yaw rate remain unchanged.

For manual validation after loading the changed nodes, check that valid
`/dt/predictions` arrays report horizon 5 s with 51 points ending at offset 5 s,
and status reports scale 0.5. In an isolated operator-run test, TTC values of
2.0, just above 2.0, 3.5, just above 3.5, and 5.0 seconds should produce states
3, 2, 2, 1, and 1. A complete clear check remains 0 and missing input remains -1.
Do not inject test warnings into the live vehicle graph.

## Operator-run offline checks

The deterministic checks are prepared in `tests/manual_collision_checks.py`.
They have not been executed during implementation. To run them manually after
building the package:

```bash
/home/paper/detection_tracking/scripts/with_env.sh /home/paper/detection_tracking/.venv/bin/python -B /home/paper/detection_tracking/ws/src/dt_collision_monitor/tests/manual_collision_checks.py --run
```

The explicit `--run` gate prevents an accidental bare invocation from importing
or running the geometry. The checks cover simultaneous versus different-time
crossings, stationary occupancy, crossings between samples, rigid scene
transforms, incomplete time/path coverage, full pose-age advancement, input
immutability, invalid inputs, and finite metadata. They use no ROS calls. They
do not test the ROS wrapper, input synchronization, TF plumbing, watchdog timing,
or vehicle behavior; those remain separate manual checks.

## Manual evaluation checklist

The user performs all runtime and vehicle tests. Compare reported target IDs,
time to conflict, position, coverage, and incomplete-input reasons with the
actual scene:

1. Crossing target and vehicle arrive together: expect `collision`.
2. Paths cross at different times: expect `clear` with valid complete inputs.
3. Rear-left target passes without entering the modeled vehicle occupancy:
   proximity alone must not trigger a warning.
4. Vehicle stationary and target approaches the body: expect a conflict when
   the target's predicted occupied region reaches the body.
5. A missing forecast, tracker timeout, or unavailable required TF:
   expect `unknown` unless another target already establishes a collision.
   With a missing/empty path and valid measured motion, expect
   `ego_path_source=measured_motion` and the appropriate collision decision.
6. A previously reported warning followed by incomplete data must not be
   misreported as a new `clear` assessment.
7. In an isolated manual test session or approved maintenance window, interrupt
   a test input stream (not a live vehicle node) and verify the monitor reports
   `unknown` after its configured delivery timeout. A stalled ROS clock must
   not leave an old `clear` assessment appearing healthy: its wall-time
   watchdog checks receipt age and whether ROS time is advancing. A stale/reset
   callback during a check invalidates that result before publication.
   If the monitor itself stops,
   consumers must recognize the missing output; nonlatched publication does
   not provide an automatic substitute message.

The defaults are 1 second for track/prediction/status delivery and active-path/
odometry freshness, and 0.5 seconds for TF pose age. These are monitor-only
qualification rules; they do not change tracker visualization or prediction
gates. Acquisition age is reported rather than rejected by a separate source
age threshold. The remaining absolute forecast horizon must still be usable.

This package is local integration code; it does not incorporate the detector or
AB3DMOT implementation and does not grant new redistribution rights to those
separately licensed components.

# Lookup-assisted vehicle speed control

Start planning with the same `~/5_planning.bash` and existing
`path_tracker/launch/path_tracking.launch`. The tracker remains one ROS node at
20 Hz. The launch loads `cfg/tracker.yaml` and the new `cfg/throttle_map.yaml`.
No new process, vehicle topic, or change to the interaction launch is required.
Restart the planning launch after updating the binaries/configuration.

## Command path and units

```text
existing path curvature calculation + /speed_limit
  -> SpeedController: reference ramp -> measured lookup + bounded PID trim
  -> /cmd_vel_tracker
  -> hl_ctrl_mux (positive percentages pass through; obstacle braking retained)
  -> /cmd_ll_ctrl_auto -> ll_ctrl_mux -> /cmd_ll_ctrl_raw
  -> existing hardware steering calibration -> /cmd_ll_ctrl -> Arduino
```

Positive `linear.x` is FINAL throttle percent (0–100), not speed in m/s or a
normalized acceleration. `angular.z` remains the existing Stanley steering in
degrees; the shared hardware steering offset still applies. Both positive PC
`tanh` mappings have been removed. Negative brake commands keep their separate
legacy shaping, including the second negative mapping in `hl_ctrl_mux` and its
collision-state 0/1 emergency command of -90. Ordinary obstacle slowdown comes
from `/speed_limit`; the mux no longer applies an additional throttle multiplier.
The old `slowdown_ratio` launch argument is accepted only for compatibility and
has no effect. Its dynamic reconfigure control has been removed.

## Calibration table

Edit `cfg/throttle_map.yaml` and restart planning to reload it. An optional launch
argument `throttle_map:=/absolute/path/to/map.yaml` selects another table. The
entries must have positive, strictly increasing `speed_mps` and nondecreasing
positive `throttle_percent` values no greater than 100. A missing/invalid table
inhibits positive drive and reports an error.

The table uses unique-message final-five-second means from the original stable
10–60% runs plus the valid 25% (20:39:14) and 28% (20:40:32) runs on 2026-10-22.
The void 20:38:50 run and the short 57%/80% terminal plateaus are excluded.
Example base commands are approximately 24.4% at 1.75 m/s, 27.1% at 2.0 m/s and
56.6% at 3.5 m/s. These are interpolated initial estimates, not repeatability
measurements over different grades, loads and battery states.

There is no upper extrapolation: positive requested speed is capped at the last
measured point (about 3.636 m/s) as well as `/speed_limit`. Below the first
measured speed (about 0.197 m/s), the startup reference fades the first measured
10% command from zero. This is only a startup shaping rule, not an identified
steady-speed or breakaway calibration below 10%. Nonpositive targets take the
separate stop/brake branch; the existing negative endpoint target means stop.

## Feedback and live tuning

Select `/path_tracker/path_tracker_node` in rqt_reconfigure, then the **Traction**
group. Persistent values live in `cfg/tracker.yaml`; live changes do not rewrite
that file. New traction gain units differ from the old normalized gains:

| Parameter | Initial value | Meaning |
| --- | --- | --- |
| speed_Kp | 8.0 | Throttle percentage points per m/s error |
| speed_Ki | 0.0 | Percentage points per (m/s × s); initially disabled |
| speed_Kd | 0.0 | Percentage points per m/s²; derivative on measured speed |
| speed_integral_limit_percent | 5.0 | Absolute I correction limit, percentage points |
| speed_correction_limit_percent | 10.0 | Absolute combined PID correction limit |
| reference_accel | 0.20 | Normal reference increase, m/s² |
| reference_decel | 1.50 | Normal reference decrease, m/s²; zero-speed stops bypass this ramp |
| throttle_rise_percent_per_second | 20.0 | Normal positive-command increase, points/s |
| throttle_fall_percent_per_second | 10.0 | Normal positive-command decrease, points/s |
| feedback_timeout | 0.5 | Maximum /odom arrival/header age in seconds |

The initial traction controller is lookup plus P assistance. After vehicle
verification, a small `speed_Ki` (for example 0.3 in the NEW units) can correct
residual steady error. These are vehicle-trial starting settings, not gains
proven by a closed-loop experiment. Existing `PID_Kp/PID_Ki/PID_Kd`,
`integral_output_limit`, `accel_max` and `tanh_gain` now describe ONLY the separate
legacy brake branch. They retain their previous values; do not use those
fields to tune positive traction.

Speed feedback remains the unrounded magnitude of `/odom.twist.twist.linear` in
m/s, not CAN. In the current vehicle stack `/pose_to_odom_tf` differentiates
`/laser_odom_stamped` poses to produce that velocity. `/path_tracker/current_speed`
still reports forward vx rounded to 0.1 m/s; diagnostics contain the exact speed
actually used. The estimator and CAN conversion have not been changed.

Integration uses real monotonic control dt. Anti-windup includes the lookup
bias, PID correction limit, final command bounds and slew limits. Ki=0 clears
hidden history; changing a positive Ki retains the bounded contribution.
Derivative uses the odometry sample interval and is held between samples.

Stops/endpoints bypass comfort ramps, cancel lookup drive, reset traction
history and use the legacy braking branch. Mode transitions reset history;
positive autonomous commands are enabled only in mode 3. Stale/nonfinite
feedback inhibits positive drive and takes the stop branch. Ordinary speed
errors use the trim, without resetting cruise I at each target crossing.

The hard `/speed_limit` always caps the shaped reference. If actual speed exceeds
that hard limit by `overspeed_enter_margin` (0.2 m/s), traction is immediately
zeroed to coast, bypassing the fall ramp; a newly reduced hard limit triggers
this once excess exceeds the exit margin. Drive resumes below the exit margin
(0.05 m/s), with the normal rise ramp. Integration is frozen during this coast;
its bounded value is retained rather than abruptly erased. This coasting policy
is not a newly calibrated brake model. Collision stops still use the existing
higher-priority braking override. A timing gap longer than `pid_max_dt` resets
control history without integrating the gap.

Curvature-reduced positive targets now additionally support proportional turn
braking, capped at 50% final demand after mux shaping. Entry/release margins are
0.30/0.10 m/s above the curve target, with separate tuning in the TurnBraking
dynamic-reconfigure group. See [TURN_BRAKING.md](TURN_BRAKING.md). Straight-line
hard-limit overspeed keeps the coasting policy above; obstacle stops retain
their separate 100% override.

## Diagnostics and recording

Hold Xbox B in autonomous mode to temporarily stop with a zero speed target and
active braking; release it to resume normal autonomous speed control. B overrides
A. Status is published on `/temporary_stop/active` and `/temporary_stop/status`.
See [JOYSTICK_TEMPORARY_STOP.md](JOYSTICK_TEMPORARY_STOP.md) for mapping, disconnect
behavior and how the manager retains its route during the intentional stop.

`/path_tracker/pid_debug` remains a `diagnostic_msgs/DiagnosticArray` at 20 Hz.
It records requested/effective/reference speed, measured speed and feedback age,
base throttle, P/I/D in percentage points, bounded correction, raw/limited
command, slew limiting, calibrated coverage, stop/coast/mode and timing status.
Legacy brake contributions are named separately as `brake_*_term_normalized`.
`tracker_command_percent` is this node's command, not an Arduino acknowledgement;
use the final `/cmd_ll_ctrl` recording to see downstream overrides/multipliers.

Your existing `~/7_record.bash LABEL` records the diagnostic and final command
chain. Its source snapshot now includes `speed_controller.hpp` and
`throttle_map.yaml`. No separate recording or launch command is needed.

Compilation was performed without starting ROS nodes, private masters, tests or
vehicle motion. Closed-loop performance is left for vehicle verification.

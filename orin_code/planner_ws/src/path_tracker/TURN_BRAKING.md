# Active turn-overspeed braking

Restart the usual planning launch to load the rebuilt tracker. No new nodes,
topics or launch arguments are required. Vehicle verification remains manual.

During normal autonomous tracking, when curvature reduces the positive path
speed target below the external speed ceiling, the tracker can apply proportional
braking rather than only reducing throttle. It activates when measured /odom
speed exceeds the curve target by 0.30 m/s, and releases at 0.10 m/s excess.
The check uses the requested curve target directly, without waiting for the
internal reference-deceleration ramp to finish.

Final brake percentage = min(50, 40 * max(0, actual speed - curve target - 0.10)).

The percentage is the requested actuator demand, not a calibrated physical force.
Examples after activation: 0.30 m/s excess gives 8%, 0.60 gives 20%, 1.00 gives
36%, and 1.35 or more reaches the 50% cap. Throttle is zero during this branch;
traction integration is frozen, and drive resumes through the existing 20 points/s
rise limit. The old stop/brake branch still takes priority for nonpositive
targets, invalid feedback or faults.

The tracker compensates for the HL mux's fixed 2.5 tanh gain: its intermediate
negative command is inverse-shaped, so the final automatic command stays within
the requested 50% limit. Intermediate /cmd_vel_tracker and tracker_command_percent
values therefore differ from the final brake percentage. Any future change to
the mux's negative shaping must update the inverse mapping in speed_controller.hpp.

Live tuning: /path_tracker/path_tracker_node, TurnBraking group:

- turn_brake_limit_percent: 50; set 0 to disable this feature.
- turn_brake_Kp: 40 final percentage points per m/s above the release margin.
- turn_brake_enter_margin: 0.30 m/s.
- turn_brake_exit_margin: 0.10 m/s, kept below the entry margin.

Persistent defaults are in cfg/tracker.yaml. Live edits do not rewrite YAML.
/path_tracker/pid_debug reports turn_braking_active and turn_brake_final_percent.

This applies to ordinary global and committed /path_plan tracking. Hold-A remains
at its existing force-forward behavior; straight-line overspeed retains the
previous hard-limit coasting policy. Obstacle-only stop demand remains 100%,
reference_decel remains 1.5 m/s^2, speed_distance_gain remains 0.8, and the front
buffer remains 3 m. Turn k_gain stays 5; the proposed increase to 8 is not applied.
Steering, Arduino, fault handling and watchdog settings are unchanged.

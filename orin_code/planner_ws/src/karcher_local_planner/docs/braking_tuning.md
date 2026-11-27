# Obstacle braking and ordinary speed reductions

The normal planning launch needs no new arguments. Restart planning after edits.

- `hl_ctrl_mux/launch/hl_ctrl_mux.launch` sets `obstacle_stop_brake_percent: 100.0`.
  The HL mux sends -100 for a confirmed obstacle-only stop with otherwise valid
  control inputs. This branch bypasses tanh, so the output remains -100.
  Voice/pose stops, command faults and watchdog behavior retain their existing
  handling. Hold-A still bypasses only obstacle stops under its existing rules.
- `launch/collision.launch` sets `speed_distance_gain: 0.8`. With current speed
  `v` in m/s, the stop trigger is `3 + 3*(0.5 + 0.8*max(0,v-0.5))` metres along
  the checked path until padded-footprint contact. The front buffer remains 3 m.
- `path_tracker/cfg/tracker.yaml` sets `reference_decel: 1.5` m/s^2, also available
  in the tracker's dynamic reconfigure. This lowers the internal reference
  faster during ordinary positive-target reductions; it does not command
  1.5 m/s^2 of physical braking. Zero-speed stops bypass this reference ramp.

Turn gain remains 5, with the existing 15 m preview; the proposed increase to 8
has not been applied. Curvature-reduced positive targets now use proportional
turn-overspeed braking, entering at 0.30 m/s excess and releasing at 0.10 m/s.
Its final brake demand is capped at 50% after mux shaping. See path_tracker's
TURN_BRAKING.md and TurnBraking dynamic-reconfigure group for tuning. Straight
tracking and hold-A retain their previous behavior. Steering and Arduino code
are unchanged.

The request percentage represents the configured brake actuator demand, not a
calibrated physical force. Vehicle verification remains manual; no test master,
vehicle commands, live parameter writes or node restarts are part of this update.

# Hold-A override and axle-based collision checking

The existing planning launch starts the updated tracker, collision detector,
rollout checker, replanning manager and command muxes. No extra launch is needed.
Restart planning **and** interaction after installing this update: ROS message
definitions changed, and the speed-limit node now publishes a separate ceiling.
Do not mix the previous manager/checker/tracker binaries with the new messages.
Run the following in separate terminals after stopping their previous launches.

```bash
bash ~/5_planning.bash
bash ~/6_interaction.bash
```

## Hold A

Enter autonomous mode, release A, then hold A. The tracker requests **1.75 m/s
(6.3 km/h)** using the existing lookup table and speed PID. Acceleration and
throttle rise settings still apply, so reaching the target takes time.

This bypasses LiDAR and road-boundary obstacle stops, not interaction stop state 2, faults, invalid
localization/reference paths, stale speed feedback, unknown states or physical
Pause/manual modes. B or the left brake trigger cancels the override. Releasing
A immediately restores ordinary control: an obstacle still requiring a stop
causes the mux to brake. Joystick messages expire after 0.3 s. After a disconnect
or autonomous-mode entry, release A before pressing it again.
A fault interrupting an active override also requires a new release/press.

Defaults are in `path_tracker/cfg/tracker.yaml`, loaded by the existing tracker
launch. The high-level mux reads these same tracker parameters at startup:

```yaml
force_forward_speed: 1.75
force_forward_button: 0          # Current Xbox-layout A
force_forward_cancel_button: 1   # B
force_forward_brake_axis: 2       # LT: +1 released, -1 pressed
force_forward_brake_button: -1   # Disabled; optional button-style brake
force_forward_joy_timeout: 0.3
control_safety_timeout: 0.5
```

Joystick mapping/timeout changes require restarting planning. Disable the brake
axis with `-1` when using a button-style brake and set its button index instead.
The speed override is limited to 1.75 m/s or a lower non-obstacle/max-speed cap.
The single speed-limit node publishes the authorized cap on `/speed_limit`
while A is active, normally 1.75 m/s. The tracker reports that cap on
`/force_forward/speed_limit`; zero means inactive, and reports expire after
0.3 s. `/speed_limit/non_obstacle` remains the interaction/replanning ceiling
and is never raised by this echo. See `docs/hold_a_speed_limit.md`.

## Steering and route ownership

During autonomous obstacle/interaction stops and manager waits, the tracker
continues updating its steering goal against the original global route at 20 Hz.
Braking does not freeze the steering target. Normal motion follows the selected
original or frozen committed route. Hold A uses original-global steering.
During ordinary stops, collision prediction still checks the selected motion
route, allowing a newly committed bypass to clear the stop. The steering-only
global reference does not replace that route. During hold-A movement, collision
prediction uses the global route that the vehicle is actually being asked to
follow, while continuing to report obstacles and faults truthfully.
The global steering projection is bounded to 3 m lateral distance and uses an
independent progress anchor; it does not rewrite committed route progress.

The front-axle distance tolerance is **2.0 m** for both original-global and
committed replanned routes. Matching settings are persisted in tracker
`manager_tracking_error`, manager `tracking_error`, and rollout validator
`validation_tracking_error`, including their C++ defaults. The manager also
uses its tracking bound during candidate acceptance. Heading, input-health,
collision, global-deviation and global-rejoin checks remain unchanged.

The manager retains its commitment and pauses stall timing and preview
acceptance during an authorized override. After release, it resumes normal
validation and progress handling. Invalid localization/global geometry stops
motion and holds the last steering command rather than using an invalid goal.

Hardware Pause centring is handled by the owner's Arduino firmware. This update
does not modify firmware, Pause-mode handling, or the hardware steering trim.
The final Arduino topic remains `/cmd_ll_ctrl`, through the existing calibration
node consuming `/cmd_ll_ctrl_raw`.

## Collision geometry

The active ego collision detector uses the shared paired-axle model, initialized
from synchronized `base_link` and `front_link` positions. A forward connector
joins the selected route before constructing its swept body poses. See
`docs/ego_paired_axle_collision.md`. Green bumper/contact visualization remains;
blue footprint boxes remain disabled.

Rollout candidate and retained-path validation continue to use `AxlePath` in
`include/karcher_local_planner/axle_path.hpp`. The front position follows the
path; the rear is the most recent continuous intersection of the traversed path
with a **2.9 m radius circle** around the front. Thus wheelbase is measured as
straight-line distance, not distance along a bend. The rear-to-front direction
defines body heading, avoiding instant tangent-based rotation at path vertices.

New rollout predictions start with synchronized measured `base_link` and `front_link`
positions. The initial rear-to-front span bridges the path history that is not
available yet. Retained paths that start behind the vehicle reconstruct their
history from their saved first pose. Ambiguous/discontinuous axle association
is rejected rather than selecting a distant crossing of the route. This is a
two-point pose approximation; real axles do not trace identical curves in turns.

The padded rectangle remains front-referenced: 0.625 m forward, 3.125 m rearward
and 0.775 m on each side, with the existing 3.35 m by 1.35 m body. Rollout `side_margin` is 0.10 m; independent `front_margin` remains 0.40 m. Ego lateral padding is 0.05 m per side. Rear padding is 0.0 m for both checkers. The rollout
prefix exclusion remains **5 m** along the front path. This does not remove
obstacles from a spatial 5 m zone: a checked rectangle can extend behind its
reference point. The active detector checks the near field without that skip.
Stop distances, debounce, rollout generation/selection settings and Stanley
gains are unchanged.

## Inspect on the vehicle

```bash
rostopic echo /force_forward/active
rostopic echo /force_forward/status
rostopic echo /collision_detector/safety_status
rostopic echo /path_tracker/target_speed_kmh
```

`/collision_detector/safety_status` atomically reports the collision state,
`healthy`, `obstacle_stop` and reason. An unhealthy decision cannot be overridden.
`/path_tracker/drive_command` atomically carries throttle/steering, validity and
override authorization to the high-level mux. `/cmd_vel_tracker` is retained for
inspection; the mux now consumes the structured drive-command topic.

In RViz, add a **Path** display for `/path_tracker/steering_path` to see the
current steering reference. Existing `/collision_detector/prediction_markers`,
`/virtual_bumper_rviz` and rollout footprint markers use the updated body poses.

Offline compilation and geometry/arbitration checks passed. No ROS master was
started, no vehicle nodes were run, no live commands were published, and no
runtime parameters or firmware were changed during this update. Driving
behavior remains for the owner to verify on the vehicle.

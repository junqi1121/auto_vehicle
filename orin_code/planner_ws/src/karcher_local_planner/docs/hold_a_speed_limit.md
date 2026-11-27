# Held-A collision override and published speed limit

Enter autonomous mode, release A, then hold A. The existing authorization gates still require fresh joystick, feedback and tracker commands, valid TF/localization and route geometry, an allowed interaction state, and a location outside the protected endpoint brake zone. B and the brake trigger cancel A; faults/disconnects require another release/press.

An authorized override now bypasses **both LiDAR and road-boundary contacts**, including a boundary under the current footprint. Normal driving still stops at those contacts, and normal rollout selection still rejects boundary-crossing candidates. The frozen committed route stays authoritative when selected; A does not select a new preview route. TF, malformed grid, missing perception, invalid route/axle geometry and other genuine faults remain non-overridable. Voice/pose stops, B and global/committed endpoint protections remain.

The tracker publishes its computed override ceiling on `/force_forward/speed_limit` (`std_msgs/Float32`, m/s). Positive values mean an authorized, valid hold-A command; zero means inactive. The ceiling is normally 1.75 m/s, further limited by the interaction/replanning ceiling and tracker max speed. The existing **single** speed-limit node subscribes to this report and publishes the effective cap on `/speed_limit`. `/speed_limit/non_obstacle` is unchanged and independent of this echo, so it cannot bootstrap override permission or lift a voice/pose stop. Unknown collision states still produce zero. Releasing A publishes zero override cap, and ordinary collision arbitration resumes. The report expires after `~force_forward_timeout` (default 0.3 s); existing controller and actuator watchdogs are unchanged.

Valid boundary stops now publish `healthy=true, obstacle_stop=true` in `/collision_detector/safety_status`, rather than looking like a failed input. The status reason and blocking-cell visualization still say `road boundary`. Genuine faults continue to publish `healthy=false`. Retained-path validation finishes geometry checks after a boundary collision before allowing an obstacle-only override; an early boundary contact cannot hide an invalid later segment.

Restart both planning and interaction normally after stopping their previous launches:

```bash
bash ~/5_planning.bash
# In another terminal:
bash ~/6_interaction.bash
```

Inspect `/force_forward/status`, `/force_forward/speed_limit`, `/speed_limit`, `/path_tracker/target_speed` and `/collision_detector/status`. The authorized override ceiling is 1.75 m/s (6.3 km/h), while target-speed display rounding may show 1.8 m/s. A nonzero speed ceiling is permission to the existing controller, not direct throttle.

No message definitions, gains, footprint sizes, braking settings, grid thresholds or vehicle firmware changed. C++ targets were compiled and Python syntax checked offline. No ROS masters, vehicle nodes or runtime tests were started.

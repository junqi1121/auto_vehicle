# DT prediction warnings through the existing collision interface

**Disabled by default: D&T is used for visualization.** Both planning and
standalone collision launches set `dt_collision_enabled=false`. The original
collision checks continue to control stopping/slowing. Detection boxes, tracking
IDs, history and predicted paths do not require the optional collision monitor.

Only when explicitly enabled, the existing `collision_detector` subscribes to `/dt/collision_state`
(`std_msgs/Int8`) and merges it with its own geometry/fault decision immediately
before publishing. It remains the single publisher of `/collision_data`
(`std_msgs/Int16`) and `/collision_detector/safety_status` (`CollisionStatus`).
Both outputs describe the same fused decision; the existing ego marker also
uses that result. No second collision publisher or actuator publisher is added.
The DT monitor, prediction horizon, costmap, rollout, path selection, speed-limit
node and control mux source are unchanged by this integration.

## Mapping and priority

The following mapping applies only when `dt_collision_enabled=true`.

| Fresh DT flag | DT meaning | Existing collision output when the base result permits it |
| --- | --- | --- |
| `3` | Earliest collision <= 2 s | `0` (dynamic obstacle stop), speed ceiling 0 m/s |
| `2` | Earliest collision > 2 s and <= 3.5 s | `3` (obstacle slowdown), ceiling <= 1.75 m/s |
| `1` | Earliest collision > 3.5 s and <= 5 s | `3` (obstacle slowdown), ceiling <= 1.75 m/s |
| `0` | Complete check with no collision | Retain base decision |
| `-1` or other invalid value | Unavailable/invalid assessment | Retain base decision and report degradation |
| No message or receipt age > 1 s | Unavailable DT input | Retain base decision and report degradation |

These TTC thresholds belong to the DT monitor (current defaults 2 / 3.5 / 5 s).
The collision interface consumes flags only; its status text deliberately avoids
hard-coded DT seconds. The original collision checker's own 5 s lookahead and
3 s stop threshold remain unchanged. Reducing the DT window does not override
an earlier stop required by that original check.

Base stop codes `0/1` always take priority. A faulty base decision retains its
state, `healthy=false`, reason and existing control behavior; a valid DT input
cannot convert it to a healthy decision. Only healthy base clear (`7`) or slow
(`3`) decisions can be made more restrictive by DT. A DT clear does not force
clear (`7`). Existing base stop hysteresis is unchanged. DT flags take effect at
the next collision timer evaluation (configured 10 Hz); they do not modify the
base spatial stop latch. Returning to `0`, `-1`, or timing out releases the DT
restriction, so the base result can permit movement again. This is the requested
fallback to the original collision source, not a fail-stop policy for lost DT.

The input has no header. Freshness uses monotonic receipt time; obstacle-source
and forecast validation remain the DT monitor's responsibility. The monitor
normally publishes at 5 Hz. The added 1 s timeout detects missing warning
messages; it does not reject clouds or change tracker prediction checks.

The original speed-limit arbiter maps collision `3` to 1.75 m/s (6.3 km/h).
Interaction/replanning or path limits can make the actual target lower; slowing
is a ceiling and does not command acceleration to 1.75 m/s. Ordinary collision
stops use the existing brake path. Existing mode arbitration is preserved:
autonomous mode executes the command; manual and joystick operation do not
gain a new automatic intervention. The existing authorized hold-A force-forward
override still applies to healthy obstacle stops, including a DT stop. Releasing
A resumes normal collision arbitration. No changes to that override are included.

Contact distance, stop distance, lookahead and collision footprint markers remain
the original geometric check's quantities. They are not the DT TTC or the DT
obstacle location. Read `/dt/collision_warning` for those details. The earlier
prediction-to-costmap proposal is not implemented by this change.

## Configuration and activation

`launch/collision.launch` exposes:

- `dt_collision_enabled` (default `false`): opt in to subscribing/merging DT warnings.
- `dt_collision_state_topic` (default `/dt/collision_state`).
- `dt_collision_timeout` (default `1.0` s, valid range 0.2..5 s).

`/home/paper/launch/5_planning.launch` forwards `dt_collision_enabled` and defaults
it to `false`. The executable defaults to disabled when launched without the new
parameter. There are no new package dependencies or ROS message definitions.
The monitor is still started separately by the user; it is not automatically
started by the planning launch.

No running nodes or live parameters were changed during implementation. The user
must load the updated collision executable/configuration during their own
controlled launch procedure. This document does not direct a restart on a moving
vehicle. At the next user-controlled launch, the default is already disabled;
it can also be selected explicitly with:

```bash
roslaunch /home/paper/launch/5_planning.launch dt_collision_enabled:=false
```

The existing `5_planning.bash` does not forward arguments; use the direct launch
above when selecting this option, in the usual sourced planning environment.

This parameter is read at node construction, so changing a launch file or using
`rosparam set` does not reconfigure an already-running checker. If the separate
DT collision-monitor launch is stopped by the user, the old checker stops
applying its cached DT flag after the existing 1 s receipt timeout. D&T tracker
visualization continues independently. No node was stopped or restarted as part
of the configuration change.

## Manual observation and validation

Do not inject flags into a live vehicle graph. The following commands only
observe outputs, in separate terminals:

```bash
rostopic echo /dt/collision_state
rostopic echo /collision_data
rostopic echo /collision_detector/status
rostopic echo /collision_detector/safety_status
rostopic echo /speed_limit
```

`/collision_detector/status` adds `base_state`, `base_reason`, `dt_enabled`,
`dt_state`, `dt_status`, `dt_fresh`, `dt_age_s`, `dt_timeout_s`, and
`dt_changed_state`. `dt_status` is `disabled`, `missing`, `timeout`, `unavailable`,
`invalid_state`, or `valid`. `dt_changed_state=0` can still mean DT agrees with an
existing slow/stop decision. Neither unknown DT nor base fallback is represented
as a successful DT clear.

The user should verify these cases in their controlled test setup; no numerical,
replay, ROS runtime or vehicle test was executed during implementation:

| Base result | DT flag | Expected collision output |
| --- | --- | --- |
| Healthy clear `7` | `0` | `7` |
| Healthy clear `7` | `1` or `2` | `3`, ordinary limit <= 1.75 m/s |
| Healthy clear `7` | `3` | `0`, ordinary limit 0 m/s |
| Healthy slow `3` | `3` | `0` |
| Healthy stop `0/1` | Any flag | Original stop |
| Fault stop `1` | Any flag | `1`, `healthy=false` |
| Healthy slow `3` | `0` | `3` |
| Any base result | `-1`, invalid, missing, timeout | Original base result, degradation shown |
| Any base result | Integration disabled | Original base result |

Also check transitions `3 -> 2 -> 0`, DT timeout/recovery, original obstacle-stop
release, and agreement of the two collision outputs. For ordinary stop/slow
verification, hold-A must not be active. Manual/joystick mode should keep its
existing control behavior. Check `/collision_data` has only the existing
collision detector publisher. Compile and syntax checks establish buildability,
not successful braking or prediction accuracy on the vehicle.

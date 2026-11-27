# Speed display and turning target

Start using the existing `~/5_planning.bash` after restarting the tracker to
load the updated executable. No launch changes or additional nodes are needed.

In RViz Plotter2D, plot the `data` field of these `std_msgs/Float32` topics:

| Topic | Units | Meaning |
| --- | --- | --- |
| `/path_tracker/target_speed_kmh` | km/h | Curvature-adjusted target, limited by the speed ceiling |
| `/speed_limit_kmh` | km/h | Received `/speed_limit` converted to km/h |

The target display publishes at the tracker's 20 Hz timer rate, using the
unrounded internal target. Negative endpoint/braking requests display as
0 km/h rather than reverse motion. `/speed_limit_kmh` publishes whenever a
speed-limit message arrives and retains its latest value for new subscribers.
It represents the external limit; `max_speed` can separately lower the
tracker's effective ceiling. Neither display topic feeds back into control.

The existing numeric topics keep their original m/s units and semantics:
`/speed_limit`, `/path_tracker/target_speed`, and `/path_tracker/current_speed`.
The old marker publisher `/path_tracker/speed_text` has been removed. No RViz
Marker display or TF is needed to plot the new Float32 topics.

Turning reduction now starts with the effective ceiling, rather than reducing
`max_speed=3.5` first and then clipping the result to a lower external limit.
That old ordering could hide turn reduction completely when the external
limit was 2.0 m/s.

```text
ceiling = min(max_speed, /speed_limit)
turn target = ceiling / (1 + k_gain * maximum absolute path curvature)
```

The existing minimum-speed floor is bounded by the ceiling, so it cannot
override an obstacle/station limit or a zero-speed stop. Endpoint stops and
the existing curvature computation/local-path window remain in effect.

With the saved `k_gain=5.0`, `min_speed=0.5`, and a 2.0 m/s ceiling:

| Geometry | Target m/s | Target km/h |
| --- | ---: | ---: |
| Straight | 2.00 | 7.2 |
| 20 m radius (curvature 0.05/m) | 1.60 | 5.8 |
| 10 m radius (curvature 0.10/m) | 1.33 | 4.8 |
| 5 m radius (curvature 0.20/m) | 1.00 | 3.6 |

These are examples of computed targets, not measured tracking performance.
Because the tracker uses maximum curvature over its local path, it can slow
before the vehicle actually reaches a bend and remain slow while that bend
is still in the local window.

Tune `k_gain` under `/path_tracker/path_tracker_node` in rqt_reconfigure:
increase it for more turn slowdown; decrease it for less. `min_speed` controls
the ordinary turn-speed floor. Save accepted values in `cfg/tracker.yaml` to
preserve them across restarts. The shipped gain is 5.0; turning reduction uses
the effective speed ceiling. Existing reference acceleration/deceleration and
throttle slew settings continue shaping the response. Default `stanley_A` is 0.9. Steering
calibration, PID gains, collision detection, and preview-only replanning are
unchanged.

The node was built in isolation under
`/home/paper/interaction/.runtime/speed-float-display-update`. No ROS masters,
vehicle processes, runtime tests, or recordings were started.

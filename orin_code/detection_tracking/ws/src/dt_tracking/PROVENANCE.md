# Algorithm provenance and local adaptation

Reference project: https://github.com/xinshuoweng/AB3DMOT

Reference commit: `61f3bd72574093e367916c757b4747ca445f978c`

Commit timestamp: `2023-05-24T15:23:25Z`

Original authors: Xinshuo Weng, Jianren Wang, David Held and Kris Kitani.
Publication: *3D Multi-Object Tracking: A Baseline and New Evaluation Metrics*,
IROS 2020; related AB3DMOT paper, ECCVW 2020.

The original license was retrieved verbatim from this exact commit and preserved
at `licenses/AB3DMOT-LICENSE.txt`. It limits use to noncommercial internal research
and governs derivatives. No permissive replacement license is asserted here.

The following reference files were inspected:

- [model.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/model.py)
- [kalman_filter.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/kalman_filter.py)
- [matching.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/matching.py)
- [box.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/box.py)
- [dist_metrics.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/dist_metrics.py)
- [kitti_oxts.py](https://github.com/xinshuoweng/AB3DMOT/blob/61f3bd72574093e367916c757b4747ca445f978c/AB3DMOT_libs/kitti_oxts.py)

`core.py` is a focused local derivative/reimplementation of the algorithm. It is
not an unmodified installation of upstream AB3DMOT and does not claim benchmark
equivalence. Its state is `[x,y,z,yaw,length,width,height,vx,vy,vz]`. It retains
the seven-dimensional observation matrix, high initial velocity uncertainty,
Kalman prediction/update, heading disambiguation, convex polygon overlap/GIoU,
greedy/Hungarian matching, and seven reference CenterPoint class thresholds.

Deliberate differences are:

1. ROS z-up geometric-center boxes replace camera y-down bottom-center boxes.
   All planar overlap and height calculations use the new convention together.
2. Acquisition-time ROS TF replaces indexed KITTI calibration/OXTS data. Tracking
   happens in a fixed local coordinate frame, avoiding a moving-frame KF state.
3. Actual elapsed seconds replace unit frame steps. Process covariance uses a
   constant-acceleration-noise model plus yaw/dimension random walks. Noise
   parameters therefore need manual tuning for the vehicle, sensor and rate.
4. Time-based expiry, wall-clock input-loss handling, timestamp validation and
   discontinuity resets replace dataset-sequence assumptions. Track IDs remain
   monotonic during resets within the process. Stream gaps alone do not reset
   state: objects matched in the previous processed frame get one full-dt
   association opportunity before unmatched expiry. Already-unmatched objects
   retain bounded last-seen expiry. The wall watchdog hides output and clears
   recent paths and future forecasts while retaining bounded internal KF state/IDs
   for the next real measurement; it never advances state during input loss.
5. Finite-value checks, dimensional/tilt limits, capped message sizes, global
   score ranking and a spatial association gate bound and validate work.
6. All tentative tracks are explicitly labeled. Confirmation hit requirements
   come from the upstream class settings, but the startup-frame output exception
   is removed. Scores retain the latest matched observation.
7. Image rendering, dataset I/O/evaluation, affinity export, Numba decorations,
   toolbox imports and batch-processing commands are omitted. Quaternion/TF and
   ROS publication code are new local adapter code.
8. An optional detector-velocity initialization is available but disabled by
   default. Seven-dimensional box updates do not fuse detector velocity.
9. Local visualization adds current cubes, class/ID text and qualified future
   paths of confirmed objects. Cubes and bounded recent matched paths default on.
   Suppressed forecasts append their reason to class/ID labels. Past paths reset across missing detections, excessive timestamp
   gaps and tracker resets. Neither path type is planner output.
10. An independent visualization frame projects confirmed boxes, their full 3D
    orientations, label anchors, recent history and the complete forecast using
    one current acquisition-time TF. No future-time TF is requested. Authoritative
    tracks, forecasts and stored histories remain in the
    tracking frame. Display TF failures clear visualization without resetting
    valid tracking; changing the display frame does not cure tracking-frame jumps.
11. Delayed inputs are accepted by default when their timestamp, acquisition TF
    and other validity checks remain usable. A strict age-rejection option is
    retained. Dynamic age/freshness status and amber delayed-result annotations
    distinguish old measurements from currently available processing, without
    changing acquisition timestamps. Separate forecast messages explicitly name
    their present-time forecast origin while retaining the source header.
12. Prediction uses the full acquisition interval across stream pauses. Explicit
    finite-value checks reject numerical overflow; there is no time cap or
    covariance saturation to force old IDs to match. Status separates retained
    internal tracks from published objects and reports input intervals, watchdog
    clears and resumptions independently of true state resets.
13. `motion.py` is a new local per-ID planar motion/forecast layer, not an upstream
    AB3DMOT feature or benchmarked extension. It uses matched center observations,
    covariance and innovation checks, recent-evidence qualification and bounded
    class-specific speed/turn gates. All six enabled classes, including pedestrians,
    use a joint Cartesian constant-turn-rate EKF `[x,y,vx,vy,yaw_rate]`.
    Mean angular velocity is constant during prediction and updated from matched
    centers. Zero rate is the straight-motion limit of the same model. Confidence
    flags no longer select a separate CV forecast. Box yaw is not a yaw-rate measurement. The association
    KF and its full-dt gap behavior remain independent of this layer.
14. `/dt/predictions` carries explicit quality reasons, original acquisition time,
    a separate forecast start, finite uncertainty metadata, and 31 samples over
    three seconds only when qualified. Forecasting operates on copied state.
    Watchdog clears invalidate motion qualification without deleting association
    IDs. Valid source-time motion supplies `/dt/tracks.velocity`; otherwise the
    existing CV estimate is preserved and its fallback is identified in status.
15. Default classes select native CenterPoint IDs 0, 1, 3, 6, 7 and 8 (car, truck,
    bus, motorcycle, bicycle, pedestrian). All six share the constant-turn-rate
    forecasting path. The ten-name map and existing track message
    definitions are unchanged. Predictions are estimates without road, route,
    interaction or intent reasoning, and do not establish vehicle suitability.

Runtime import dependencies: NumPy, SciPy, FilterPy, rospy, tf2_ros, geometry_msgs,
std_msgs, visualization_msgs, jsk_recognition_msgs and locally generated dt_msgs.
FilterPy remains its separately licensed dependency; its upstream is
https://github.com/rlabbe/filterpy .

No model weights, inference, tracker execution, replay, live-node startup or tests
were performed while authoring this package. Review of source is not evidence of
runtime correctness or vehicle suitability.

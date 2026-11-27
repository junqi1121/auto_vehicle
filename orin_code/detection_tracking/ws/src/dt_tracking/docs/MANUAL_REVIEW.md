# Operator-run review and acceptance checks

These are instructions for the user to perform when appropriate. None were run
during installation. They are not permission to change or restart existing nodes.

Start with a separate recording/offline ROS environment when available. Preserve
the existing vehicle launch, TF publishers and planner inputs. When intentionally
running alongside the live stack, use only the additional `/dt/` nodes and outputs.

1. **Environment and identity.** Confirm the tracker process uses the private
   `.venv` interpreter and only publishes `/dt/predictions` and the four documented
   `/dt/tracks*` topics. Existing topics must retain their original publishers. Confirm the
   exact class map, length/width/height, quaternion yaw and geometric centers
   against known boxes before judging tracking quality.
2. **TF and timestamps.** Confirm acquisition-time transforms from the detector
   frame into a continuous `odom` frame exist across the recording. A stationary
   roadside object should remain stationary in odom as the vehicle translates
   and turns. Check that output headers equal the corresponding detector input
   timestamp. Authoritative `/dt/tracks` frame IDs should be `odom`, while
   `/dt/tracks/boxes` and every marker should use `visualization_frame` (default
   `map`). Use RViz's `map` Fixed Frame for this default map overlay. Do not
   substitute latest TF.
3. **Basic identities and velocity.** Observe an isolated car/pedestrian across
   frames. ID should persist, dimensions/yaw should remain plausible, estimated
   velocity should be in m/s, and a stationary object's velocity should approach
   zero. Examine startup transients before trusting velocity. Test turning and
   crossing objects; association has no learned re-identification. Motion-course
   yaw rate comes from the separate motion estimator, not detector box rotation.
   In RViz, add a MarkerArray display for `/dt/tracks/markers` and confirm that
   `class #ID` labels agree with `/dt/tracks` IDs and `/dt/tracks/boxes` labels.
   The default cyan path is a qualified future forecast alongside current cubes.
   Confirm cubes and gray history remain visible during forecast warm-up/rejection,
   with the reason appended to class/ID labels. Default gray recent paths should follow matched centers,
   retain at most 3 seconds/50 points, and begin only after confirmation. In a
   `base_link` display, all points in the historical trail should be transformed
   using the current acquisition-time vehicle pose, so they remain a coherent
   vehicle-relative view of that history. It does not represent future motion.
   Check a known tilted transform in an isolated dataset: box full orientation,
   label position and all path points must rotate/translate consistently, rather
   than only changing frame IDs or discarding roll/pitch.
4. **Confirmation.** Default cars, trucks, buses and pedestrians use one hit; motorcycles and
   bicycles require three cumulative matched hits. This is separate from motion
   qualification (at least two recent matches spanning 0.1 s). Tentative
   objects appear with `confirmed=false` in `/dt/tracks`; visualization topics
   include only confirmed tracks. Verify default published native class IDs are
   exactly the subset 0/1/3/6/7/8, with no renumbering. Trucks and buses must have
   motion-estimator support and qualify for forecasts using the same gates as cars.
   Other classes are filtered from
   the default `/dt/detections` output too; this does not change existing obstacle topics.
5. **Dropped detections.** On a controlled recorded sequence, a short explicit
   empty detection frame should produce predictions with increasing
   `time_since_update`. Unmatched tracks must disappear after `max_age_seconds`
   of acquisition time when input frames continue. Scores
   are the previous matched score, not a new detection confidence. Labels remain
   class/ID plus any suppression reason; `time_since_update` identifies coasting. No predicted positions should extend the
   recent path; reacquisition should start a new segment without connecting the
   two sides of a missed-detection gap.
6. **Input loss.** Stop only the new detector or pause only an isolated replay.
   After `input_timeout_seconds`, the watchdog should publish empty track/box
   arrays plus an empty prediction array, marker deletion, and stale status. The header must keep the last
   acquisition timestamp. Cubes, labels and paths must all disappear. This
   indicates unavailable perception, not a clear environment. Internal IDs/KF
   state must remain retained, with `published_tracks=0`, `stale=true`, and
   `retained_tracks` reporting their count. The timeout counter should increment
   once, without incrementing resets. Resume with the same isolated stationary
   or constant-velocity object and valid continuous TF after a 1.3-second or
   longer acquisition gap: a normally matching object observed immediately
   before the gap should keep its ID and hits, use the full prediction interval,
   and start a new recent-path segment. The retained ID's future path must remain
   unavailable until motion qualification rebuilds recent evidence. Repeat with a long acquisition gap but
   less than one second between wall-clock message arrivals; no blanket reset
   should occur in that case either. Expect `last_input_gap_sec` to show the gap.
   The existing vehicle pipeline must remain running.

   Separately, resume with an empty detection frame: objects beyond their
   unmatched lifetime should expire. Also test an object already unmatched before
   the pause: its existing last-seen expiry must remain bounded, without revival
   merely because the whole stream paused. New detections must be able to use
   capacity released by expired tracks. A match is not guaranteed for changing
   motion or crowded scenes. In an isolated core harness, examine long-dt state
   and covariance growth; numerical failure must report a reset, not publish
   nonfinite output. These checks have not been executed automatically.
7. **Time and TF failures.** In an isolated recording environment, exercise
   duplicate/backward stamps, a recording seek, missing transforms and a known
   large localization/TF discontinuity. Expect the documented ignored/reset/stale
   statuses; IDs must not be reused after resets and old paths must not be joined
   to new tracks. Small frame jumps below the
   configurable heuristic thresholds are not guaranteed to be detected. Exercise
   a missing display-only TF separately: authoritative odom tracks and IDs should
   continue, boxes/markers should clear, and `visualization_state=tf_unavailable`
   with a nonempty `visualization_error` should remain visible in status. This
   differs from missing input-to-tracking TF, which clears tracking itself.
   On display-TF recovery, recent matched history should reappear without an ID
   reset. A map/base_link display does not itself correct odom discontinuities.
   With default `allow_delayed_inputs=true`, an otherwise valid delayed detection
   whose acquisition TF is still available should be processed with its original
   stamp. Expect `input_delayed=true`, `measurement_fresh=false`, and amber markers
   with class/ID and suppression-reason labels. `stale=false` then means processing is
   available, not that the measurement is current. Observe `input_age_sec` increase
   on heartbeats without any geometry retimestamping. In a separate strict-mode
   run (`allow_delayed_inputs=false`), data above `max_input_age_seconds` should
   produce `delayed_detection_rejected`. Future/zero stamps and a zero ROS clock
   must remain invalid in either mode. Slower-than-one-Hz output should still
   clear stale visualization between arrivals, but the watchdog must not itself
   discard IDs or filter state. Normal association and unmatched expiry determine
   whether an object keeps its ID on the next measurement.
   With default `motion.max_source_age_sec=0`, old source data must not be rejected
   merely by age, and the full elapsed interval must be used for compensation.
   Uncertainty can still make a forecast invalid; that is not a tracker reset.
   A positive age threshold is opt-in only. On an isolated low-noise fixture,
   check propagation beyond five seconds without an implicit age cutoff or dt clamp.
8. **Input rejection.** With a separate synthetic/offline publisher, check
   invalid quaternions, NaN/infinite values, zero/negative dimensions, impossible
   confidence, class mismatches, excessively tilted boxes and arrays above the
   input cap. Inspect rejection counters. Never inject synthetic detections into
   a running detector's topic while evaluating the live vehicle.
9. **Load and capacity.** Review callback latency, CPU use, memory, input/output
   age, truncation counters and existing-stack latency. The default bounds are
   2,048 validated inputs, 128 associated detections and 128 tracks. Dense scenes
   can lose detections/track births at these bounds. Isolation of packages does
   not isolate CPU/RAM or ROS network traffic.
10. **Manual stop and rollback.** Stop only the new `/dt` processes. Their shutdown
    sends deletion/empty messages; marker lifetime also limits persistence.
    Existing AV processes require no restart or reconfiguration. Files under the
    isolated detection_tracking root can remain inactive for later review.
11. **Forecast timing and quality.** In an isolated recording, examine
    `/dt/predictions`: `header.stamp` must equal the detection/track stamp and
    `header.frame_id` must be `odom`. `forecast_start` names the separately captured
    ROS publication origin; sample times are that origin plus `time_from_start`.
    Every valid prediction must contain exactly 31 aligned points/uncertainties
    from 0 to 3 s at 0.1 s intervals. Source-time speed/velocity and turn rate must
    not be confused with origin-time state. All arrays must be empty when invalid,
    with a reason and finite metadata. Confirm no lines before two matches
    spanning 0.1 s or after motion-quality/coasting limits fail. Passing this
    warm-up alone does not guarantee sufficiently small source-motion uncertainty.
    The forecast-position uncertainty cutoff is disabled by default; a finite
    forecast above the old 8 m limit should remain publishable if other gates pass.
    Inspect its per-point `position_std`; visibility does not establish accuracy.
    Compare a stationary target, straight-moving car, controlled turn, pedestrian,
    detector yaw flip, brief missed observation, outlier and abrupt course change.
    A detector yaw flip alone must not produce a turn. At low speed an unreliable
    course yaw rate must not be displayed as a reliable measurement. Check
    `motion_valid`, `yaw_rate_valid`, uncertainty and the per-ID velocity source in
    status before interpreting speed. Check `model=constant_turn_rate_ekf` and the
    per-ID `prediction_motion` status map. Both vehicles and pedestrians should
    use constant angular velocity in the filter and forecast. False `yaw_rate_valid`
    means the rate is not qualified; it must not silently force a CV model.
    Forecast copies must not change association
    poses/IDs simply because prediction publication is enabled.
12. **Forecast display and clearing.** RViz `map` Fixed Frame should show current cubes, labels
    and qualified `dt_predictions` LINE_STRIPs on `/dt/tracks/markers`; default-enabled
    past paths use a distinct gray style. All 31 future points must use the one
    map-from-odom transform at source time, with no missing-future-TF errors.
    A map correction can move the entire overlay; it does not prove odom continuity.
    Prediction headers must stay at source time. Watchdog, reset, expired ID and
    invalid quality must delete the prior line. Missing display TF clears markers
    but must leave valid odom predictions available. Compare point uncertainty
    growth against actual recordings; these uncalibrated limits and kinematic
    forecasts are not an assessment of collision risk or planner readiness.

Useful operator-invoked observations after deliberately starting the new nodes:

```bash
rostopic echo /dt/tracks/status
rostopic echo -n 1 /dt/tracks/header
rostopic echo -n 1 /dt/tracks/objects
rostopic echo -n 1 /dt/predictions
rosnode info /dt/tracker
```

An optional CPU-only core regression script is available for a separate manual
check. It does not import ROS, initialize nodes, use the GPU, sleep to simulate
gaps, or connect to the vehicle graph. It uses `config/tracker.yaml` and synthetic
timestamped boxes. It checks stationary/moving ID continuity across 1.3-second
and longer gaps, full elapsed-time propagation, finite state/covariance, resumed
empty-frame expiry, previously unmatched expiry, capacity release, and monotonic
IDs after a backward-time reset. The constant-motion case seeds a known velocity
only within that test; detector-velocity initialization remains off in the actual
configuration. Numerical-library threads are limited to one in the test process.

Run only when you choose; this script has **not been executed automatically**:

```bash
cd /home/paper/detection_tracking
./.venv/bin/python ws/src/dt_tracking/tests/manual_gap_checks.py
```

The script is not registered with catkin or the build/start scripts. It tests the
CPU core, not ROS watchdog behavior, TF, visualization, detection quality or
real vehicle motion. Those still require the separate manual checks above.

An additional manual motion script covers analytic turns and the zero-rate limit,
the Cartesian transition Jacobian, motion learned from centers, source-age compensation,
forecast immutability, angular-noise lateral covariance growth, stationary box-heading flips,
vehicle and pedestrian turn forecasts, rejection
and requalification, and retained IDs after input gaps. It has been syntax-checked
but **not executed**. Clean analytic fixtures lower noise and relax future
uncertainty bounds to isolate the math; they do not validate production tuning.
It uses one numerical-library thread, has no ROS/GPU work, and is not registered
with the build or launch scripts:

```bash
cd /home/paper/detection_tracking
./.venv/bin/python ws/src/dt_tracking/tests/manual_motion_checks.py
```

The topic checks above do not by themselves establish acceptable accuracy or
real-time performance. Compare annotated local recordings and detection choices
(raw cloud versus ground/ROI filtering) before considering integration with any
planner. No planner integration is implemented here.

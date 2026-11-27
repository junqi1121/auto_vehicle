# dt_tracking

This package is a local ROS1 adapter and CPU implementation derived from the
AB3DMOT tracking algorithm. It is installed for **manual shadow evaluation**.
Creating or building the package does not start a ROS node. The implementation
has not been executed or tested on this vehicle during installation.

Use is governed by the upstream **noncommercial internal research** license in
[licenses/AB3DMOT-LICENSE.txt](licenses/AB3DMOT-LICENSE.txt). This is not a grant of
permission for commercial deployment. See [PROVENANCE.md](PROVENANCE.md) for the
exact upstream commit and the differences from the reference implementation.

## Inputs and outputs

Input `/dt/detections` is `dt_msgs/Detection3DArray`. The header must contain the
original point cloud acquisition timestamp and the actual box coordinate frame.
Boxes use ROS axes (x forward, y left, z up), geometric centers, and dimensions
`x=length`, `y=width`, `z=height`. Quaternion orientation must be valid. Confidence
is in `[0,1]`. The class ID/name pair must agree with `config/tracker.yaml`.

| Topic | Message | Meaning |
| --- | --- | --- |
| `/dt/tracks` | `dt_msgs/TrackedObjectArray` | Acquisition-time tracks in `odom`, including unconfirmed tracks; qualified smoothed motion velocity when available, otherwise explicit association-CV fallback. |
| `/dt/predictions` | `dt_msgs/Prediction3DArray` | Per-ID motion quality and bounded 3-second forecasts in `odom`; acquisition header and separate forecast origin. |
| `/dt/tracks/boxes` | `jsk_recognition_msgs/BoundingBoxArray` | Confirmed visualization boxes in `visualization_frame`, default `map`; label is track ID, value is last matched detection score. |
| `/dt/tracks/markers` | `visualization_msgs/MarkerArray` | Confirmed current boxes, class/ID labels and qualified future paths in `map` by default; optional past paths. |
| `/dt/tracks/status` | `std_msgs/String` | JSON availability/status and cumulative rejection/reset counters. |

There are no planner outputs, TF broadcasts, vehicle controls, or existing
obstacle-topic publications. Output remaps outside `/dt/` are rejected at startup.
The existing planner does not gain a tracked-velocity interface from this package.
Empty arrays accompanied by stale/error status mean **tracking is unavailable**;
they do not mean the scene is clear.

The six default categories are car, truck, bus, motorcycle, bicycle and pedestrian,
keeping the model's native IDs **0, 1, 3, 6, 7, 8**. The full ten-entry class-name map stays
unchanged. Other categories are filtered from the default `/dt` detector output;
the model still executes all inference heads. Optional legacy association classes
remain configurable, but do not gain a motion forecast model automatically.

## Tracking behavior

The core retains AB3DMOT's 10-dimensional constant-velocity state, seven box
measurements, pi-equivalent heading correction, class-specific association
thresholds, generalized 3D IoU and center-distance matching. The default greedy
association matches upstream's nuScenes/CenterPoint setting. Hungarian matching
is selectable. Confirmation uses the reference class-specific hit requirements;
the output does not include upstream's special first-frames confirmation bypass.

Detections are transformed into `odom` at their acquisition timestamp before
tracking. A missing TF clears old output and reports `tf_unavailable`; latest TF
is never substituted. The Kalman transition and process covariance use measured
seconds between updates. Position, yaw and dimensions are measured; velocity is
estimated. Detector velocity is unused by default. Enabling initialization from
detector velocity is valid only after confirming that it is an absolute object
velocity expressed in the input frame, not an uncorrected ego-relative velocity.

Normal output preserves each input timestamp, including prediction through an
explicit empty detection frame. `time_since_update` gives seconds since the
track's last matched detection, while score retains its last matched score.
Roll/pitch are not estimated; their covariance entries are set to a large value.
Boxes tilted beyond the configured upright-model tolerance are rejected.

A separate per-ID motion estimator consumes matched positions and scores in the
tracking frame. All six classes, including pedestrians, use the joint Cartesian
constant-turn-rate state `[x,y,vx,vy,yaw_rate]`. Angular velocity is learned from
matched centers and couples into both filtered velocity and future positions;
detector box-heading changes are not yaw-rate measurements. The estimated mean
rate stays constant during propagation while its covariance can grow. Zero rate
gives the exact straight-motion limit, and zero speed requires no heading division.
This estimator does not replace the association KF, box poses or dimensions.

`yaw_rate_valid` is confidence metadata. Its recent-evidence thresholds do not
discard the angular-rate state, veto a turn using a separate CV filter, or switch
the forecast to a straight model. Rate starts at zero; two observations can
estimate velocity but do not establish a turn. Finite/speed/rate limits and the
existing source-motion uncertainty checks still determine availability.

The supplied launch configuration requires 0.35 confidence for detector
publication and tracker admission, including updates to existing tracks.
The motion filter's separate confidence threshold remains 0.2; inputs below
0.35 are filtered before reaching it under this launch configuration.
Forecast qualification requires at least two recent matches spanning 0.1 s,
bounded uncertainty and speed, and a usable observation. Source/observation-age
rejection is disabled by default (`max_source_age_sec: 0.0`); positive values
explicitly re-enable that optional gate. The unmatched coasting limit is 0.35 s, and motion qualification
restarts after an observation gap above 0.75 s. Nested `motion` parameters in the
YAML expose these gates. Source-motion covariance checks remain active.
The future-position uncertainty cutoff is disabled by default with
`max_forecast_position_std_m: 0.0`; positive values explicitly re-enable it.
Finite uncertainty values are still calculated and published for every point.
This changes prediction validity and trajectory publication as well as RViz;
visible forecasts can have large uncertainty.
`valid=false` predictions carry a reason and **empty point arrays**: a warming,
stale or uncertain estimate never becomes a fabricated zero-speed future line.

`/dt/predictions.header` retains the detection acquisition stamp and `odom` frame.
Its shared `forecast_start` is the ROS time captured for that publication. A copy
of qualified motion is propagated from source time to this origin, then sampled
at 0.1 s intervals through 5 s: 51 points including both ends. Each point time is
`forecast_start + time_from_start[i]`. Source-time velocity, speed, course yaw rate,
their uncertainty and validity flags stay explicit; `last_observation_stamp`
identifies the last observation accepted by the motion filter, which may precede
the association update after a rejected motion sample. `position_std` uses the
largest XY covariance eigenvalue within the approximate filter model; it is not
a guaranteed error bound or calibrated collision probability. Vertical center stays
at the source box height. Forecast copies never advance live association state.

The default `prediction_yaw_rate_scale: 0.5` halves course yaw rate only in the
future projection after `forecast_start`. Full-rate propagation still compensates
for source delay, so changing the scale does not shift the first forecast point.
The stored EKF estimate, source-time yaw-rate metadata, qualification gates,
linear speed, historical paths and association IDs remain unchanged. The copy's
yaw covariance/cross-covariance and angular process noise are scaled consistently
with the projected rate. This is a tuning assumption, not improved measurement
confidence. A scale of 1 restores the original forecast; valid values are (0, 1].
The standalone forecast helper retains its 3 s / scale 1 defaults for existing
callers; the ROS node explicitly passes its configured 5 s / scale 0.5 values.

`/dt/tracks.velocity` uses qualified source-time planar motion (z velocity zero).
While motion is unavailable it retains the association KF's existing CV velocity;
`track_velocity_sources` in status explicitly identifies the source for each ID.
The prediction `model` identifies `constant_turn_rate_ekf`. Angular metadata is
also visible per ID in `/dt/tracks/status.prediction_motion`, using rad/s.
`yaw_rate_rps` is the unscaled source estimate; `forecast_yaw_rate_rps` is the
scaled rate used for the future line. The status also reports
`prediction_yaw_rate_scale` and `prediction_horizon_sec`.
Check `motion_valid` before trusting reported speed. Existing track message
definitions and pose covariance semantics remain unchanged.

RViz defaults to current-object cubes, labels such as `car #42` and `dt_predictions`
future LINE_STRIP markers. Labels contain class and ID plus the reason when a
forecast is suppressed, e.g. `car #42 [warming_up]`. Speed, turn rate,
forecast rejection reasons and freshness remain in `/dt/predictions` and
`/dt/tracks/status`; coasting is available through track `time_since_update`.
`show_track_cubes=true` and `show_track_paths=true` by default;
`show_predictions` and `show_track_labels` are true. `/dt/tracks/boxes` remains an
optional diagnostic (`publish_track_boxes=true`). Current cubes remain visible
when a forecast is warming up or rejected, subject to normal track confirmation,
expiry, watchdog and visualization TF availability.

Default gray `dt_track_paths` are past matched estimates, bounded to 3 s and 50
points. No coasting point is added; reacquisition, gaps above 0.5 s and resets start
new segments. `history_seconds`, `history_max_points`, `history_max_gap_seconds`,
`track_label_height_m` and `track_path_width_m` control appearance/bounds. All
markers retain acquisition headers and finite lifetimes. History does not depend
on forecast validity. A stationary object's path can have negligible length.

`visualization_frame` is independent of `tracking_frame` and defaults to
`map`; `base_link` is another selectable display frame. One TF lookup from the
tracking frame into the visualization frame, at the current acquisition timestamp,
projects box centers and full 3D orientations, label anchors, and every past or
future path point. No lookup at a future time is needed. The whole path uses that
same current acquisition transform: historical points
are never stored in the moving `base_link` frame or transformed using different
vehicle poses. Dimensions remain length/width/height along the transformed box
axes. The authoritative `/dt/tracks` poses, velocities and covariance remain in
the tracking frame, as does the tracker state and stored history.

If display TF is unavailable or invalid, only visualization is cleared: empty
boxes and `DELETEALL` markers retain the chosen display frame and acquisition
timestamp. Tracking and observed history continue when their own TF is healthy.
Status always includes `visualization_frame`, `visualization_state` and
`visualization_error`; a display error is not hidden by a successful tracking
update. Empty/reset/watchdog clears do not require display TF. No latest-TF
fallback or frame-locked marker behavior is used.

Changing the display frame does **not** repair jumps in the tracking frame.
Existing discontinuity resets still apply, and odom continuity needs manual
verification. A map display can also move if the map-to-odom localization
transform changes. Use RViz's `map` Fixed Frame for the default map overlay.
Select `visualization_frame:=base_link` and RViz's `base_link` Fixed Frame for a
vehicle-relative view.

An input-stream gap does not reset all tracks. Objects matched in the previous
processed frame get one normal prediction/association opportunity when a new
measurement arrives, using the full acquisition-time interval. A successful
match retains the ID, confirmation hits and velocity estimate. Association gates
still apply; a long pause or changed motion can legitimately prevent a match.
No elapsed-time cap or covariance clamp is used to force ID continuity. Very long
intervals increase model uncertainty; nonfinite model/state/covariance values
cause the explicit numerical-error reset instead of being published.

`max_age_seconds` (1 second) is an **unmatched-object lifetime**, not an input-gap
limit. Objects already unmatched before a pause retain their bounded last-seen
expiry. Objects matched immediately before the pause first get their association
opportunity; if still unmatched and older than this lifetime, they expire before
new tracks are created. An explicit empty detection frame is an opportunity with
no matches, so it can expire old objects even after a long pause.

A wall-clock watchdog clears all published outputs and recent paths after
`input_timeout_seconds`, even if ROS time is paused, but retains the bounded
internal KF state, IDs, acquisition stamp and TF continuity reference. It
publishes empty arrays and marker deletion at the **last input timestamp**, not
synthetic fresh predictions. State does not advance while detections are absent.
The next valid measurement must pass the normal TF, timestamp and association
checks before any retained object becomes visible again. Recovered IDs start new
path segments; a stale interval is never drawn as an observed path. The watchdog
also invalidates motion qualification and clears predictions, so a retained ID
must rebuild recent evidence before a future path can return.

`allow_delayed_inputs` defaults to `true`: a completed detection is processed even
when its acquisition timestamp is older than `max_input_age_seconds` (1 second).
That limit becomes a warning threshold. Setting `allow_delayed_inputs:=false`
restores age-based rejection. Zero/invalid stamps, an unavailable ROS clock and
excessively future timestamps are still rejected. Acquisition-time TF, ordered
timestamp handling, input bounds, track expiry and the input-loss watchdog are
unchanged. The 10-second TF buffer can still make sufficiently old data unusable.

Status distinguishes processing availability from measurement age: `stale` means
the tracking stream is unavailable or has timed out; it is not proof of a fresh
measurement when false. `input_age_sec` is recomputed from ROS time and the last
acquisition header on every status publication, including heartbeats.
`input_delayed` marks ages above the warning threshold, while `measurement_fresh`
requires both available tracking and an age within the permitted freshness range.
With no valid clock/stamp, age is JSON `null` and `measurement_fresh` is false.
The acceptance policy and threshold are included in status too.
`tracks` counts internal tracks; `published_tracks` counts the latest published
objects. While unavailable, `retained_tracks` explicitly reports hidden internal
tracks, which are not current obstacle observations. Status includes the last
processed acquisition interval (`last_input_gap_sec`), unmatched lifetime,
watchdog timeout, and `stream_gap_resets_enabled=false`. Timeout and resumption
counters are separate from explicit resets. Watchdog status is
`input_timeout_output_cleared_state_retained`; successful resumption reports
`input_resumed` without claiming that every old ID matched.

Delayed boxes, labels and paths appear amber. Labels keep class/ID and any
prediction suppression reason;
status age continues increasing independently between geometry publications.
Original acquisition headers and `time_since_update` remain intact: the latter
measures time since a matched detection within the acquisition timeline, not
current wall-clock age. Track boxes remain at acquisition time. Only the separate
qualified forecast is propagated to its explicitly named `forecast_start`.
Accepting a delayed result does not guarantee an association or continuous IDs.

Backward timestamps, source frame changes and detected TF jumps reset state;
input gaps alone do not. Duplicate timestamps are ignored and cannot keep the watchdog alive. IDs
are not reused after resets. The TF jump detector bounds translation and rotation
changes with configurable rates and margins; it cannot prove frame continuity or
detect every small localization correction. If input is already in the tracking
frame, TF is identity and cannot reveal changes to that frame's world definition.
Continuity of this vehicle's `odom` frame still needs manual verification.

At most 2,048 input detections are validated per message. Larger arrays are
rejected with unavailable status. Supported valid detections are globally sorted
by score before selecting at most 128; this avoids bias from CenterPoint's
per-task ordering. At most 128 tracks are retained, bounding association work to
16,384 candidate pairs before distance gating. These are workload bounds, not a
hard real-time latency guarantee; CPU scheduling remains shared with the vehicle.

## Manual startup and configuration

Use the workspace's process-local environment supplied by the top-level install
instructions. The launch file explicitly selects
`/home/paper/detection_tracking/.venv/bin/python` and does not alter shell profiles.
When the vehicle operator chooses to begin a shadow test:

```bash
roslaunch dt_tracking tracker.launch tracking_frame:=odom visualization_frame:=map
```

This command starts an additional tracker node; it must not be run as an
installation check. Change `visualization_frame:=base_link` to request vehicle-relative display
geometry; `tracking_frame` remains a separate choice. `python_executable` and
`config` are explicit launch arguments. Use `allow_delayed_inputs:=false` only
when intentionally requesting strict rejection above the age threshold.
The default configuration lives at `config/tracker.yaml`. No automatic respawn,
startup service, or system package installation is part of this package.

Private Python requirements are NumPy, SciPy and FilterPy. ROS Python modules and
the generated messages must be visible only in this process's environment. Numba,
llvmlite, LLVM, OpenCV, PyTorch, dataset SDKs and Xinshuo's toolbox are not imported
by this runtime. FilterPy's declared packaging dependency on matplotlib is handled
by the top-level private environment, although this node does not plot images.

Read [docs/MANUAL_REVIEW.md](docs/MANUAL_REVIEW.md) before choosing a first run.

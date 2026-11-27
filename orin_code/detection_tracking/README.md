# Isolated detection and tracking

CUDA-CenterPoint detection and an AB3DMOT-derived ROS tracking adapter for the
vehicle's existing Jetson AGX Orin / ROS Noetic installation. All project files,
Python dependencies, build products, models, caches, and logs live here.

The implementation reads the existing LiDAR/TF graph and publishes application
outputs under `/dt`. It does not modify the existing Patchwork++, obstacle-grid,
map, planner, control, sensor, or localization configuration. There is no automatic
startup, service, shell-profile modification, or planner connection.

## Installation status and boundaries

- Existing CUDA 11.4, TensorRT 8.5.2, cuDNN 8.6, protobuf, compilers, and ROS packages
  are reused. No apt packages or shared libraries were installed or upgraded.
- Python dependencies are installed in `.venv`; exact versions are recorded in
  `requirements.lock.txt`. NumPy/SciPy use aarch64 wheels. No Numba/LLVM, PyTorch,
  training environment, or system Python changes are required.
- `ws/src/dt_centerpoint` wraps the pinned NVIDIA C++ runtime; `ws/src/dt_tracking`
  contains the explicitly documented AB3DMOT adaptation; `ws/src/dt_msgs` defines
  geometric-center, ROS-axis messages.
- The native workspace build completed successfully. Python dependency metadata,
  shell syntax, and Python/XML syntax were checked without executing the tracker
  or detector. See `logs/build.log` and `artifacts/installation_manifest.json`.
- Engine generation, inference, node launches, bag replay, and runtime tests are
  deliberately manual. A successful build is not a validated detection system.
- AB3DMOT's upstream license is **noncommercial internal research only**. Read
  `ws/src/dt_tracking/licenses/AB3DMOT-LICENSE.txt` before use beyond that scope.
  NVIDIA's included source retains its upstream notices.

## Manual preparation and launch

Run these only when you decide the vehicle and shared GPU workload permit it.

The vehicle-style entrypoint is `bash ~/7_detection_tracking.bash`, which launches
`~/launch/7_detection_tracking.launch` through the same private environment and
preflight checks. It accepts ROS launch arguments, for example
`bash ~/7_detection_tracking.bash max_inference_hz:=5.0` to set the cap explicitly.
It never generates the engine automatically. The direct project commands below
remain available.

```bash
cd /home/paper/detection_tracking

# CPU-only, one low-priority worker. Does not launch ROS or run inference.
./scripts/build.sh

# GPU operation: creates the engine for this Orin and installed TensorRT.
# Uses tactic timing and up to 4096 MiB workspace; skips the inference benchmark.
# Never invoked automatically by the build or launch scripts.
./scripts/build_engine.sh

# Starts only /dt/centerpoint and /dt/tracker against the existing ROS master.
# Uses /merged_points (Helios + E1). Ctrl-C stops only this new roslaunch tree.
./scripts/start.sh
```

The default is **uncapped inference** (`max_inference_hz:=0.0`). A single worker
processes the newest valid ten-sweep snapshot as soon as it is available and the
previous inference finishes. To select an optional 5 Hz cap instead:

```bash
./scripts/start.sh max_inference_hz:=5.0
```

Cloud acquisition/TF alignment and history collection run independently of the
single inference worker. Pending inference work is bounded to the newest snapshot;
intermediate reference frames can be superseded when inference cannot keep up,
while their scans still contribute to history. There is no unbounded backlog or
promise to infer every 10 Hz input. The tracker updates on real detection messages.
Actual throughput remains limited by input rate, processing, GPU availability,
and valid timestamps/TF. Uncapping can increase shared GPU use and affect existing
YOLO/pose/voice workloads. Low CPU scheduling priority does not isolate GPU time
or memory bandwidth. The detector reads the setting only at startup.
If the `/dt` stack is already running,
the user must manually stop that launch and relaunch it to apply the new default;
editing these files does not change the running process. Existing vehicle nodes
do not need restarting.

Engine generation optimizes the bundled neck/head ONNX model into an FP16 TensorRT
plan for this Orin and installed TensorRT version; it does not train the model.
Its persistent outputs are `models/centerpoint_rpn.plan`, `models/engine.sha256`,
`models/engine_versions.txt`, and `logs/engine_build_*.log`. It installs no packages,
changes no current vehicle model/configuration, and starts/restarts no ROS nodes.
It refuses to overwrite an existing engine. The **4096 MiB workspace limit is not
a cap on total memory use**: model, CUDA context and builder allocations add
overhead. GPU tactic timing can slow other GPU users despite `--buildOnly` and
CPU nice priority. Once the build process exits, it leaves files rather than a
background inference service. Run this step only in a suitable maintenance window.

`start.sh` checks for a binary, an existing engine, an existing ROS master, and
conflicting detection/tracking publishers before launch. It never builds an engine,
starts roscore, or replaces an existing `/dt` publisher. Direct `roslaunch` calls
bypass those preflight checks; prefer the script. Existing ROS_MASTER_URI/ROS_IP
settings are preserved. Environment setup affects only the launched subprocess.

## Inputs and output topics

| Topic | Type | Meaning |
|---|---|---|
| `/merged_points` | `sensor_msgs/PointCloud2` | Existing raw Helios + E1 merged input in `base_link` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Existing transforms; read only |
| `/dt/detections` | `dt_msgs/Detection3DArray` | Car, truck, bus, motorcycle, bicycle and pedestrian detections, in `helios` |
| `/dt/detections/boxes` | `jsk_recognition_msgs/BoundingBoxArray` | Detection visualization in `visualization_frame` (default `map`) |
| `/dt/diagnostics/centerpoint` | `diagnostic_msgs/DiagnosticArray` | Detector freshness/cache/drop/latency status |
| `/dt/tracks` | `dt_msgs/TrackedObjectArray` | IDs, state, velocity, covariance, confirmation, age in `odom` |
| `/dt/tracks/boxes` | `jsk_recognition_msgs/BoundingBoxArray` | Confirmed track visualization in `visualization_frame`; label is track ID |
| `/dt/tracks/markers` | `visualization_msgs/MarkerArray` | Current track boxes, class/ID labels and qualified three-second future lines in `visualization_frame` |
| `/dt/predictions` | `dt_msgs/Prediction3DArray` | Per-ID motion validity and timed future positions in `odom`; explicit forecast origin |
| `/dt/tracks/status` | `std_msgs/String` | JSON tracker health/counters |

ROS's normal `/rosout` logging and parameter registration still occur when you
launch the new nodes. There is no publisher to actuator/control topics, existing
planner topics, or TF. Nothing subscribes the current planner to `/dt` outputs.

The array stamp is the reference LiDAR acquisition time. Box positions are
geometric centers, dimensions are **length, width, height**, yaw is right-handed
about +Z, and velocity is metres/second in the array frame. The tracker normally
estimates velocity from successive detections; detector-velocity initialization
is disabled. Read message comments and the tracker provenance for distinctions
from the KITTI-oriented upstream interface.

In RViz, add a **MarkerArray** display for `/dt/tracks/markers` and use `map`
as the fixed frame for the default map overlay. Confirmed tracks show a label
such as `car #42`. When a forecast is suppressed, its reason is appended, for
example `car #42 [warming_up]`. Qualified motion
produces a future line sampled every 0.1 seconds for three seconds (31 points).
Motion values and forecast rejection reasons also remain in `/dt/predictions`
and `/dt/tracks/status`; speed and turn rate are not appended to the label.
Current track cubes are on by default (`show_track_cubes: true`) and remain visible
while motion is warming up or its forecast is unavailable. Past history is on
by default (`show_track_paths: true`): gray recent paths accompany cyan future
lines, independently of whether a forecast is valid. The separate
`/dt/tracks/boxes` topic remains available for diagnostic visualization.
Temporarily unmatched tracks expose coasting through `time_since_update`; forecasts
have a separate short coasting limit. Expiry, resets and input timeout clear the display. IDs are
local to a tracker process and can change after expiry or a process restart.

All three visualization topics use the independent `visualization_frame` setting,
which defaults to `map`. For a vehicle-relative view, choose `base_link` on your
next manual launch and use `base_link` as RViz's fixed frame:

```bash
bash ~/7_detection_tracking.bash visualization_frame:=base_link
```

Box centers and full orientations, label anchors, and path points are transformed
with TF at the current detection acquisition timestamp. All historical and future
path points use that same transform into the display frame; future TF is never
requested. Dimensions remain
object-local. Missing display TF clears only visualization and reports its
unavailability; it does not relabel untransformed coordinates or substitute the
latest TF. No tracking/inference state is changed by this display setting.

The detector's temporal alignment and the tracker's state/history still use
`odom`; `/dt/detections` stays in `helios`, and `/dt/tracks` stays in `odom` by
default. A moving `base_link` is unsuitable as the existing tracker's internal
fixed frame. Changing the display frame does not repair odometry jumps: existing
discontinuity guards can still reset tracks, and smaller jumps may affect IDs or
velocity. `map` can also jump when global localization corrects the pose. Using
`map` as RViz's fixed frame adds that correction even with `base_link` markers.
Diagnosing or changing the existing localization/TF stack requires a separate
review. No TensorRT engine rebuild is required for a display-frame change.

## Model and sensor assumptions

The bundled model is the nuScenes ten-sweep CenterPoint model. Input features are
packed explicitly as `[x, y, z, intensity, sweep_age_seconds]`, with current-sweep
age zero. ROS ring numbers and absolute point timestamps are not model features.
Raw numeric intensity is preserved rather than divided by 255.

The adapter honors the incoming `header.frame_id`; the existing merger publishes
both sensors in `base_link`. It uses acquisition-time TF to align scans through
`odom` and express model input in `helios`. Keeping `model_frame: helios` describes
the model coordinate system, not a restriction to Helios points. No mounting
calibration is hardcoded or applied twice. It waits for
ten valid sweeps and rejects invalid timestamps, malformed inputs, and unavailable transforms.
Memory and input counts are bounded. Per-sweep sampling keeps the total within
the model's 300,000-point limit.

The existing `/two_pcl_merge_node` must be running, normally through
`~/launch/5_planning.launch`. The detection/tracking launch only subscribes to its
output; it never starts a second merger or alters the existing node. Both original
clouds contribute to the merged input before bounded per-sweep sampling.

The merger permits up to **0.1 seconds of sensor-pair skew**, stamps the whole
merged cloud with the Helios stamp, and applies mounting TF separately to each
sensor. It does not align vehicle motion between the two sensor acquisitions.
Although point timestamps are retained, this detector adapter uses the merged
header timestamp for each sweep. These limitations matter for moving objects and
ego turns; they require manual dual-sensor validation.

This implementation performs **rigid sweep alignment, not within-scan deskew**.
The existing local odometry is projected to 2D, so it does not provide full
six-degree-of-freedom motion compensation. Sensor intensity response, beam layout,
height, sampling, mounting tilt, and site conditions differ from nuScenes; accuracy
must be assessed manually. The ten scans span roughly 0.9 seconds at a 10 Hz
input rate, independently of the inference rate; this is historical context,
not a promise of detector freshness or accuracy.

Existing Patchwork++ and the static map remain separate. No ground-removal or
map-boundary clipping is applied to detector input. Published detections and
default tracking select car (native ID 0), truck (1), bus (3), motorcycle (6),
bicycle (7), and pedestrian (8). The ten-class name/ID mapping is not renumbered. The engine
still evaluates all ten classes; publication filtering does not reduce its GPU
inference work. `output_classes` controls detector publication, and
`tracked_classes` controls tracker inputs. Unknown/unclassified obstacles and
other classes remain the concern of the existing obstacle pipeline.

The supplied launch configuration requires confidence **0.35** for both detector
publication (`centerpoint.yaml: score_threshold`) and tracker admission
(`tracker.yaml: min_score`), including updates to existing tracks. Motion's
separate confidence threshold stays at 0.2. This configuration change requires
only the user's manual `/dt` relaunch, with no code or TensorRT engine build.

## Motion estimation and five-second forecasts

AB3DMOT-derived box association and IDs remain in place. Each associated object
also has a motion estimator fed by its raw matched XY detection centers, rather
than detector box yaw or twice-smoothed positions. All six classes, including
pedestrians, use one Cartesian constant-turn-rate EKF with state
`[x, y, vx, vy, yaw_rate]`. Angular velocity rotates the estimated linear velocity
and curves the position forecast. Its predicted mean is constant between
measurements; new matched centers update it. At zero angular velocity the same
model reduces smoothly to straight constant-velocity motion, without switching
filters. Course yaw rate means change in direction of travel, not rotation of
the detected box. `yaw_rate_valid` reports confidence in that estimate; it does
not switch the forecast back to a straight model.

Forecasts require recent matched observations, sufficient time span, confidence
and bounded uncertainty. Defaults require at least two recent matches spanning
0.1 seconds. Angular velocity starts at zero and needs subsequent observations
to become identifiable; the earliest forecast can therefore be straight.
Turn-evidence thresholds qualify the angular-rate metadata, not model selection.
All thresholds are in the tracker YAML `motion` section and need manual tuning.
Measurement-age rejection is disabled by default
(`motion.max_source_age_sec: 0.0`); timestamps and full delay compensation remain.
The future-position uncertainty cutoff is also disabled by default
(`motion.max_forecast_position_std_m: 0.0`); a positive value re-enables it.
Forecast uncertainty is still propagated and published, so a visible line does
not imply low uncertainty. Source-motion covariance, coasting and invalid-data
checks remain. Unqualified or excessively coasting motion has
`valid=false`, an explanatory reason and no trajectory points.

`/dt/predictions.header` retains the detection acquisition stamp and tracking
frame. Its velocity/speed/yaw-rate fields describe that source time. The separate
`forecast_start` is ROS time when the forecast is constructed; each point is timed
relative to that origin. The estimator propagates a copy through the input delay
before forecasting the next five seconds, including the uncertainty accumulated
during the delay. It never advances the stored measurement state or substitutes a
fresh stamp for an old measurement. Vertical position stays at the source box
center because this is a planar motion model.

The default `prediction_yaw_rate_scale: 0.5` applies only after `forecast_start`:
future paths use half the estimated course yaw rate. The measurement filter,
source-time yaw-rate fields, delay compensation, IDs and history remain unchanged.
Forecast covariance and angular process noise are transformed with that rate
scale; this is a motion-model adjustment, not evidence of improved accuracy.
Status reports both the scale and each target's `forecast_yaw_rate_rps`.

The optional DT collision monitor checks up to five seconds with warning
thresholds 2 / 3.5 / 5 seconds for states 3 / 2 / 1. Planning defaults to
`dt_collision_enabled=false`, so D&T is used for visualization and these flags
do not control stopping/slowing once the configuration is loaded. The original
collision checker's 5 s lookahead and 3 s stop threshold remain unchanged.
Visualization does not require the separate collision monitor to run.

The existing `/dt/tracks` schema is unchanged. It reports motion-estimator
velocity when valid and the association KF velocity otherwise; per-ID status
identifies the velocity source. `/dt/predictions` carries validity and uncertainty
explicitly, including `yaw_rate` (rad/s), `yaw_rate_std` and `yaw_rate_valid`.
Status also exposes these fields and the model in its per-ID `prediction_motion`
map. Box association and its CV prediction remain unchanged; the joint turn EKF
provides motion estimates and future trajectories. A stream gap can preserve association IDs while restarting motion
qualification, so ID recovery does not immediately imply a valid future line.
These forecasts extrapolate motion; they do not predict intent, braking decisions
or road-following behavior and do not consume map segmentation or control planning.

Configuration: `~/launch/7_detection_tracking.launch`, `config/dt.launch`,
`ws/src/dt_centerpoint/config/centerpoint.yaml`, and
`ws/src/dt_tracking/config/tracker.yaml`. The rate/input defaults were updated at
the user's request; the upstream model remains trained on nuScenes. These changes
do not alter tensor shapes or require rebuilding an already compatible engine.

## Delayed input and completed results

`allow_delayed_inputs` defaults to `true` for both detector and tracker. Positive
timestamp age alone no longer discards a cloud before inference or a successfully
completed detection result afterward. The detector's `max_cloud_age_sec: 0.5` and
tracker's `max_input_age_seconds: 1.0` become delay-reporting thresholds. Original
acquisition timestamps remain on every output; delayed data is never restamped as
current data. Detector diagnostics report delay, and tracker status distinguishes
measurement freshness from processing availability. Delayed visualization remains
amber; labels contain class/ID and any prediction suppression reason, with age
available in status.

This is best-effort processing with uncapped inference by default and bounded
input/pending-work queues. It does not enqueue every scan for inference. Valid timestamps,
acquisition-time TF, ten compatible sweeps, ordering checks and memory bounds
still apply. The approximate ten-second TF cache can limit how old an input can
be processed.

The tracker no longer resets all IDs simply because successive input stamps are
more than one second apart. Tracks matched at the previous update get an
actual-time prediction and association attempt when input resumes. Tracks that
remain unmatched still expire according to `max_age_seconds`; previously lost
tracks do not acquire indefinite retention. The one-second watchdog marks output
stale and clears published tracks/predictions/markers while retaining internal filters and
IDs for the next valid measurement. It does not publish fabricated fresh states.
Backward time, invalid transforms, frame changes and numerical failures still
trigger their appropriate resets. Retaining a candidate ID does not guarantee
reassociation after a long gap, especially for turning or accelerating objects.
Forecast qualification is cleared on input timeout and rebuilt from fresh motion
observations after resumption; this does not reintroduce the blanket ID reset.

To restore age-based rejection for a manual launch, use
`bash ~/7_detection_tracking.bash allow_delayed_inputs:=false`. The setting is
read at startup. No existing node is reconfigured by editing these files, and no
engine rebuild is required.

## Manual checks

No tests or live subscriptions were run as part of installation. See
`docs/MANUAL_VALIDATION.md` for the proposed sequence, including existing-stack
latency, coordinate conventions, stationary-object velocity during ego turns,
dropouts, class mapping, and GPU/memory use. Do not connect these outputs to
planning without a separate reviewed change and validation.

Stopping the new `start.sh` process with Ctrl-C removes only the new launch tree.
Do not use broad commands such as `rosnode kill -a`. No current stack configuration
depends on this directory, so leaving it unused has no runtime inference cost.

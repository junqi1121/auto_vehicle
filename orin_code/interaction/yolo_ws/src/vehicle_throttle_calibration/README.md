# Manual throttle calibration

Hold **RB** to apply the percentage selected in dynamic reconfigure. The left
thumbstick steers with the existing mapping, and **LT** brakes with priority over
throttle. Releasing RB sends **zero throttle**: the vehicle coasts; it does not
apply the brake automatically. No Y button, arming service, step sequence,
collision input, interaction state or speed limit is required.

## Start

1. Start your normal DBW/joystick/hardware bridge (`0_dbw.bash`) and the odometry /
   localization sources you want to record. Keep the vehicle in its normal
   joystick operating mode.
2. **Stop `5_planning.bash` and its launch first.** Its low-level mux must not
   publish `/cmd_ll_ctrl_raw` at the same time as this node. The interaction launch
   is not needed for this calibration.
3. Run:

   ```bash
   cd /home/paper/interaction
   ./calibrate_throttle.bash run_label:=rb_throttle
   ```

   Optional notes:

   ```bash
   ./calibrate_throttle.bash run_label:=outbound run_notes:="level road; normal load"
   ```

4. In the automatically opened dynamic reconfigure window, choose
   `/throttle_calibration`. Set **`throttle_percent`** (default **10**, range
   **0–100**). Hold RB to apply it. Changes also apply immediately while RB is
   held. Use the left stick to steer and LT to brake.
5. Release RB between measurements; change the percentage and repeat. Press
   **Ctrl+C** in the launch terminal to finish and close the recording.

For a persistent startup percentage, edit `throttle_percent` in
[`config/calibration.yaml`](config/calibration.yaml). Dynamic changes are recorded
but do not rewrite that file. Without a GUI, launch with
`start_reconfigure_gui:=false` and set a value from another terminal:

```bash
cd /home/paper/interaction
./project.sh ros rosrun dynamic_reconfigure dynparam set /throttle_calibration throttle_percent 20.0
```

Status is available on `/throttle_calibration/status`:

```bash
./project.sh ros rostopic echo /throttle_calibration/status
```

## Commands and recording

The node publishes `geometry_msgs/Twist` at **20 Hz**:

```text
RB throttle + left-stick steering + LT brake
  -> /cmd_ll_ctrl_raw
  -> existing hardware steering calibration
  -> /cmd_ll_ctrl
  -> Arduino
```

`linear.x` is throttle percent (negative for brake), and `angular.z` is steering
in degrees. These percentages bypass the tracker's two PC throttle mappings.
The shared hardware steering offset still applies. RB is joystick button 5,
steering is axis 0 scaled to ±45°, and LT is axis 2, matching the current joystick
configuration. These mappings can be edited in `config/calibration.yaml`.

The **first RB press starts recording**. Recording continues through release,
coasting, braking and subsequent holds until Ctrl+C; no separate `7_record.bash`
is needed. Files are saved under:

```text
/home/paper/interaction/data/throttle_calibration/<timestamp>_<run_label>_<unique_suffix>/
```

- `performance.bag`: joystick, raw/final commands, `/odom`, `/Odometry`,
  `/localization`, `/laser_odom_stamped`, both CAN speed topics
  (`/vehicle/speed_kmh`, `/vehicle/speed_mps`), TF, mode, status and dynamic
  parameter updates. Only messages actually received are recorded.
- `samples.csv`: 20 Hz commands, steering, odometry speed/position/yaw rate,
  CAN speeds and feedback ages. Old feedback remains age-labelled; missing
  feedback leaves empty columns. Missing speed data never gates throttle.
- `segments.csv`: one row per RB hold at a fixed percentage. Release, braking,
  joystick loss, a percentage change or shutdown ends the segment. Speed
  statistics describe its final **5 seconds**, without declaring it steady.
- `metadata.yaml` and `source_snapshot/`: parameters, percentage changes,
  hardware trim, operator notes and copies of the command/recording code.

For an optional offline plot after finishing:

```bash
./project.sh ros rosrun vehicle_throttle_calibration summarize_calibration.py \
  /home/paper/interaction/data/throttle_calibration/YOUR_SESSION_DIRECTORY
```

This writes `calibration_report.pdf` beside the data. Inspect the speed trace and
slope before treating a hold as steady. The useful comparison is final command
percent versus `/odom` speed magnitude in m/s; CAN remains a separate comparison.
Long enough holds at several percentages will let us estimate a feedforward
throttle table later; this implementation does not change the tracker or PID.

A missing/invalid joystick message for 0.5 seconds sends zero throttle and retains
steering. Normal exit attempts a short zero-command burst. A PC power failure
cannot execute this shutdown action; this node does not change the Arduino's
communication-loss behavior.

The package has been compiled only; no ROS master, vehicle node or vehicle test
was started during implementation.

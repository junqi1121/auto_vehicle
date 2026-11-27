# Vehicle hardware steering calibration

The vehicle-base launch `/home/paper/launch/0_dbw.launch` starts this node directly
before the Arduino rosserial bridge:

```text
joystick / autonomous controller -> ll_ctrl_mux -> /cmd_ll_ctrl_raw
  -> hardware_calibration -> /cmd_ll_ctrl -> rosserial -> Arduino
```

The Arduino receives `/cmd_ll_ctrl` directly through rosserial. No serial topic
remap or Arduino firmware change is required.
The calibration applies once, after joystick/autonomous selection. Throttle,
braking and all other Twist fields are passed through unchanged. Steering is
`angular.z + steering_offset_deg`, limited to the existing hardware range of
-45 to +45 degrees. The path tracker retains its own nominal +/-30 degree limit.

In rqt_reconfigure, select `/hardware_calibration` and change
`steering_offset_deg` (default 0, range -10 to +10 degrees). The next incoming
command uses the new value. Positive increases the serial steering command;
negative decreases it. No old command is replayed when changing calibration,
and there is no periodic or latched command output.

For persistence after a launch restart, save the chosen offset in
`config/hardware_calibration.yaml`. Calibration is loaded by the vehicle-base
launch and therefore also works with joystick commands without path tracking.
The existing mode selection remains responsible for deciding which command
source is allowed to drive the vehicle.

Restart both the vehicle-base launch (`0_dbw.bash`) and planning launch
(`5_planning.bash`) after changing this routing, so the multiplexer publishes
`/cmd_ll_ctrl_raw` and the calibration node publishes the final `/cmd_ll_ctrl`.
Both launches must use the same ROS Master.

`/cmd_ll_ctrl_raw` is the nominal vehicle command for planning/collision
geometry. `/cmd_ll_ctrl` is the hardware-adjusted serial input.
`7_record.bash` records both and the live calibration parameter updates.

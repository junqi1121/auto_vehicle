# Joystick B temporary stop

Start the usual planning launch after restarting it to load the updated binaries.
No additional node, launch argument or publisher is required.

In autonomous mode (mode_state=3), hold Xbox B (button index 1) to request zero
speed. /path_tracker/target_speed and /path_tracker/target_speed_kmh publish 0
while held. The controller enters its stop/brake branch; the HL mux also reads
/joy directly and applies braking immediately, including before the next tracker
timer update. It sends -90 on an otherwise healthy temporary stop, rather than
a zero actuator command that would only coast. Higher-priority obstacle/fault
stops retain their existing handling, including 100% obstacle-only braking.

Release B to restore ordinary autonomous speed control under existing route,
voice/pose, obstacle and fault constraints. The controller resets on entry and
exit and resumes using its existing acceleration/throttle rise limits. No pause
mode or interaction-state change is made. Manual and joystick driving modes are
unchanged. Steering, camera/pointcloud processing and the collision detector
continue running.

B takes priority over A and cancels the force-forward request. If both were held,
A must be released and pressed again to regain the existing force-forward
override. Pressing B before entering autonomous mode also holds the vehicle when
auto mode is selected. A missing/malformed/stale joystick message cannot clear
an asserted stop: a valid released-button message is required to resume.

The replanning manager retains its selected route/commitment and suspends
no-progress replanning during the intentional stop. Normal input/fault checks
remain active. Normal stall monitoring resumes after release.

Read-only status topics (std_msgs/Bool and std_msgs/String, latched):

- /temporary_stop/active
- /temporary_stop/status

/path_tracker/pid_debug includes temporary_stop_active. The external /speed_limit
publisher remains the only owner of that topic; the temporary stop is applied
inside the tracker and mux. Set temporary_stop_button in cfg/tracker.yaml to
change its startup mapping; it must differ from the A force-forward button.

Vehicle verification is manual. This update does not start a test ROS master,
publish vehicle commands, change live parameters or restart running nodes.

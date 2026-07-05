# Simple Vehicle Control

A simplified vehicle control package for ROS Noetic that implements steering, throttle, and brake control.

## Overview

This package provides autonomous vehicle control by:
- **Steering Control**: Uses Ackermann steering geometry to calculate steering angles based on desired heading
- **Throttle Control**: Uses PID controller to adjust speed toward target velocity
- **Brake Control**: Applies braking when deceleration is needed

## Features

- Low-pass filter for velocity smoothing
- PID controller for throttle/speed control
- Ackermann steering model for steering angle calculation
- Configurable vehicle parameters
- 50 Hz control loop

## Installation

1. Clone or copy this package to your `ros/src` directory
2. Build with catkin:
   ```bash
   cd ~/your_workspace
   catkin_make
   ```

## Usage

### Launch the node

```bash
roslaunch simple_vehicle_control vehicle_control.launch
```

### Subscribed Topics

- `/cmd_vel` (geometry_msgs/Twist): Target velocity and angular velocity
  - `linear.x`: target forward velocity (m/s)
  - `angular.z`: target angular velocity (rad/s)
  
- `/current_velocity` (geometry_msgs/TwistStamped): Current vehicle velocity
  - `twist.linear.x`: current forward velocity (m/s)

### Published Topics

- `~/steering_cmd` (std_msgs/Float64): Steering wheel angle command (rad)
- `~/throttle_cmd` (std_msgs/Float64): Throttle command (0.0 to 1.0)
- `~/brake_cmd` (std_msgs/Float64): Brake torque command (Nm)

## Configuration

Edit `config/params.yaml` to adjust vehicle parameters:

```yaml
vehicle_mass: 1736.35      # kg
wheel_radius: 0.2413       # m
wheel_base: 2.8498         # m
steer_ratio: 14.8          # steering wheel angle / tire angle ratio
max_lat_accel: 3.0         # m/s^2
max_steer_angle: 0.4       # rad
accel_limit: 1.0           # m/s^2
decel_limit: -5.0          # m/s^2
```

## Architecture

### Components

1. **vehicle_control_node.py**: Main ROS node that subscribes to input topics and publishes control commands

2. **controller.py**: Core control logic that coordinates all sub-controllers

3. **pid.py**: PID controller for throttle control based on velocity error

4. **yaw_controller.py**: Calculates steering angle using Ackermann steering geometry

5. **lowpass_filter.py**: Low-pass filter to smooth velocity measurements

## Control Algorithm

### Steering Control
1. Adjusts angular velocity based on current velocity
2. Limits angular velocity by maximum lateral acceleration
3. Calculates turning radius from velocity and angular velocity
4. Converts radius to steering angle using Ackermann model

### Throttle Control
1. Filters current velocity with low-pass filter
2. Calculates velocity error (target - current)
3. Uses PID controller to generate throttle command
4. Converts negative throttle to brake torque

### Brake Control
- Applied when target velocity is 0 and vehicle is nearly stopped
- Applied during deceleration when throttle command becomes negative

## Example: Testing with rostopic

```bash
# Terminal 1: Start ROS master
roscore

# Terminal 2: Start the vehicle control node
roslaunch simple_vehicle_control vehicle_control.launch

# Terminal 3: Publish target velocity
rostopic pub /cmd_vel geometry_msgs/Twist "linear:
  x: 5.0
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.1" -r 10

# Terminal 4: Publish current velocity (simulate encoder feedback)
rostopic pub /current_velocity geometry_msgs/TwistStamped "header:
  seq: 0
  stamp:
    secs: 0
    nsecs: 0
  frame_id: ''
twist:
  linear:
    x: 2.0
    y: 0.0
    z: 0.0
  angular:
    x: 0.0
    y: 0.0
    z: 0.0" -r 10

# Terminal 5: Monitor output
rostopic echo /vehicle_control_node/steering_cmd
rostopic echo /vehicle_control_node/throttle_cmd
rostopic echo /vehicle_control_node/brake_cmd
```

## License

BSD

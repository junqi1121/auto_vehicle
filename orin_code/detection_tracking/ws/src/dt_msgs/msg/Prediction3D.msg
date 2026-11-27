# Identity and native class mapping match the associated tracked object.
uint32 id
uint8 class_id
string class_name
# Motion model used for this trajectory (Cartesian CV or coordinated-turn EKF).
string model
# Trajectory validity; reason explains rejection or the selected fallback.
bool valid
string reason
# Consumers must check these flags before using the corresponding motion fields.
bool motion_valid
bool yaw_rate_valid
# Last observation accepted by the motion filter; zero if unavailable.
# May precede the track's last association observation after a rejected sample.
time last_observation_stamp

# Motion state at the enclosing array.header.stamp, in array.header.frame_id.
# This is the original detection/state time, not forecast_start or publication time.
geometry_msgs/Vector3 velocity
# Speed, metres/second.
float64 speed
# Motion-course angular velocity, radians/second.
# Course is the direction of travel, not the detected box/body orientation.
float64 yaw_rate
# One-sigma standard deviations: metres/second and radians/second respectively.
float64 speed_std
float64 yaw_rate_std

# Future positions use array.header.frame_id. Each offset is relative to the
# shared array.forecast_start, not array.header.stamp. The three arrays have
# equal length; invalid trajectories have empty arrays.
duration[] time_from_start
geometry_msgs/Point[] positions
# Conservative horizontal (XY) one-sigma position standard deviation in metres,
# one value for each corresponding position.
float64[] position_std

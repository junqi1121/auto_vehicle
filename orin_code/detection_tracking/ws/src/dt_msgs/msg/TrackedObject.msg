# Pose is geometric-center, ROS z-up; dimensions are length,width,height (m).
# All coordinates and velocities use the enclosing array header.frame_id.
uint32 id
uint8 class_id
string class_name
float32 score
geometry_msgs/Pose pose
geometry_msgs/Vector3 dimensions
geometry_msgs/Vector3 velocity
# Row-major covariance for x,y,z,rot_x,rot_y,rot_z.
float64[36] pose_covariance
bool confirmed
uint32 hits
float32 time_since_update

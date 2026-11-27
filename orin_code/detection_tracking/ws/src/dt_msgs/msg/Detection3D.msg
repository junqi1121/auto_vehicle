# Pose and velocity use the enclosing array header.frame_id.
# Pose origin is the geometric box center; yaw is ROS right-handed about +Z.
# dimensions.x = length, dimensions.y = width, dimensions.z = height, metres.
# class_id follows the nuScenes order documented in config/classes.yaml.
uint8 class_id
string class_name
float32 score
geometry_msgs/Pose pose
geometry_msgs/Vector3 dimensions
# Metres/second. The consumer must check velocity_valid before use.
geometry_msgs/Vector3 velocity
bool velocity_valid

# Preserve the original detection/tracker-state stamp and tracking frame (odom).
# Prediction generation must not replace this stamp with the publication time.
std_msgs/Header header
# Shared ROS-time origin for all trajectory offsets; distinct from state time.
time forecast_start
# Requested forecast duration from forecast_start (normally three seconds).
duration horizon
Prediction3D[] predictions

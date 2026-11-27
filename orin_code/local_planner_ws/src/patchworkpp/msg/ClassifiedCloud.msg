# One indivisible classification result from one sensor acquisition.
# Original acquisition stamp and restored base_link coordinates are preserved.
std_msgs/Header header
bool valid
string error
sensor_msgs/PointCloud2 ground
sensor_msgs/PointCloud2 nonground

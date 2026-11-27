# A fresh manager decision about a separately latched /path_plan geometry.
std_msgs/Header header
# Must match /path_plan.header.stamp. Geometry has no age-based expiry.
time route_stamp
uint64 route_id
uint8 state
bool hold
# Arc length on /path_plan; useful for bounded initial tracker association.
float64 progress
float64 global_progress

# True only for ordinary operation or an obstacle-related operational hold.
# False for unavailable inputs, invalid geometry, endpoint and other faults.
bool force_forward_allowed

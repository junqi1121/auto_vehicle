# Atomic occupancy snapshot: both layers use exactly the same map geometry.
# grid is the union of LiDAR obstacles and the road boundary.
# boundary_grid contains only the boundary, allowing non-overridable checks.
nav_msgs/OccupancyGrid grid
nav_msgs/OccupancyGrid boundary_grid
bool boundary_enabled

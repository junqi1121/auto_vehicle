#pragma once
#include <karcher_local_planner/occupancy_grid_collision.hpp>
#include <karcher_local_planner/ObstacleGridLayers.h>
#include <ros/ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <string>

namespace preview {
// Consumers receive both grids atomically; a boundary can never be mistaken
// for an overridable LiDAR obstacle because another topic arrived later.
class RoadBoundaryLayer {
  bool configured_=false, enabled_=false, valid_=false;
  std::string map_, namespace_;
  ObstacleGridMap grid_;
public:
  void configure(const ros::NodeHandle& private_nh, const std::string& map, bool use_grid) {
    private_nh.param<std::string>("road_boundary_namespace",namespace_,"/local_obstacles");
    map_=map;
    bool configured=false;
    ros::param::param(namespace_+"/use_road_boundary",configured,false);
    configured_=use_grid && configured;
    enabled_=configured_; // Select atomic layers at startup; keep that subscription.
  }
  bool enabled() const { return enabled_; }
  bool ready() const { return !configured_ || valid_; }
  std::string topic() const { return namespace_+"/layers"; }
  std::size_t occupiedCount() const { return enabled_ ? grid_.occupiedCount() : 0; }
  void invalidate() { valid_=false; }
  void assign(const karcher_local_planner::ObstacleGridLayers& layers,
              std::size_t max_cells, int threshold) {
    valid_=false;
    const auto& b=layers.boundary_grid;
    const auto& g=layers.grid;
    if (b.header.frame_id!=map_ ||
        g.header.frame_id!=map_ || b.header.stamp.isZero() ||
        b.header.stamp!=g.header.stamp || b.header.seq!=g.header.seq ||
        b.info.width!=g.info.width || b.info.height!=g.info.height ||
        b.info.resolution!=g.info.resolution || b.info.origin!=g.info.origin ||
        b.data.size()!=g.data.size())
      throw std::runtime_error("invalid road boundary/combined grid snapshot");
    tf2::Quaternion q;
    tf2::fromMsg(b.info.origin.orientation,q);
    if (!std::isfinite(q.length2()) || std::abs(q.length2()-1)>1e-3 ||
        !std::isfinite(b.info.origin.position.z))
      throw std::runtime_error("invalid road boundary grid pose");
    double roll,pitch,yaw;
    tf2::Matrix3x3(q).getRPY(roll,pitch,yaw);
    if (!std::isfinite(yaw) || std::abs(roll)>0.02 || std::abs(pitch)>0.02)
      throw std::runtime_error("road boundary grid plane is tilted");
    for (std::size_t i=0;i<b.data.size();++i) {
      if (!layers.boundary_enabled && b.data[i]>=threshold)
        throw std::runtime_error("disabled road boundary layer contains occupied cells");
      if (b.data[i]>=threshold && g.data[i]<threshold)
        throw std::runtime_error("combined grid is missing road boundary cells");
    }
    nav_msgs::OccupancyGrid::ConstPtr message(new nav_msgs::OccupancyGrid(b));
    grid_.assign(message,{{b.info.origin.position.x,b.info.origin.position.y},yaw},max_cells,threshold);
    // The producer can switch to LiDAR-only snapshots when /Road_Boundary has
    // no publisher, and reactivate this layer later on the same atomic stream.
    enabled_=configured_ && layers.boundary_enabled;
    valid_=true;
  }
  int check(const GridPolygon& body, GridPolygon& blocking, std::size_t& checks,
            std::size_t budget, int threshold, bool check_partial_coverage=false) const {
    if (!ready()) throw std::runtime_error("waiting for valid road boundary layer");
    if (!enabled_) return 0;
    return grid_.check(body,blocking,checks,budget,threshold,false,check_partial_coverage);
  }
};
} // namespace preview

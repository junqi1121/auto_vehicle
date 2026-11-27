// Shared obstacle evidence for active collision checks and rollout visualization.
#include <ros/ros.h>
#include <karcher_local_planner/road_boundary_points.hpp>
#include <karcher_local_planner/ObstacleGridLayers.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

class NongroundObstacleGrid {
  using Clock=std::chrono::steady_clock;
  ros::NodeHandle nh_, private_{"~"};
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_{tf_};
  ros::Subscriber cloud_sub_, boundary_sub_;
  ros::WallTimer boundary_connection_timer_;
  ros::Publisher boundary_pub_, layers_pub_;
  preview::RoadBoundaryPoints boundary_points_;
  bool use_boundary_=true, boundary_valid_=false, have_grid_=false, cloud_valid_=false;
  bool boundary_connected_=false;
  double boundary_buffer_=0.10;
  uint32_t sequence_=0;
  nav_msgs::OccupancyGrid lidar_grid_;
  std::string last_cloud_status_;
  ros::Publisher grid_pub_, valid_pub_, status_pub_;
  std::string input_frame_, map_frame_, segmentation_ns_;
  double resolution_, min_range_, max_range_, tf_wait_, z_offset_, max_obstacle_z_;
  double forward_distance_, rear_distance_, left_distance_, right_distance_;
  double self_min_x_, self_max_x_, self_min_y_, self_max_y_;
  int max_input_points_, min_points_per_cell_, max_grid_cells_;
  unsigned width_, height_;

  static std::string frame(std::string value) {
    while (!value.empty() && value.front()=='/') value.erase(0,1);
    return value;
  }
  void validity(bool value) {
    std_msgs::Bool message; message.data=value; valid_pub_.publish(message);
  }
  void error(const std::string& reason) {
    validity(false);
    std_msgs::String message; message.data="INVALID: "+reason;
    status_pub_.publish(message);
    ROS_WARN_THROTTLE(2,"Non-ground grid: %s",reason.c_str());
  }
  bool updateBoundaryConnection() {
    const bool connected=use_boundary_ && boundary_sub_.getNumPublishers()>0;
    if (connected==boundary_connected_) return false;
    boundary_connected_=connected;
    // No publisher means no mapped boundary. Do not retain cached cells across
    // a disconnect/reconnect; a returning publisher supplies a new valid map.
    boundary_valid_=false;
    boundary_points_=preview::RoadBoundaryPoints{};
    return true;
  }
  void publishLayers() {
    updateBoundaryConnection();
    if (!have_grid_ || !cloud_valid_) return;
    if (boundary_connected_ && !boundary_valid_) {
      error("waiting for valid road boundary from connected publisher"); return;
    }
    const bool boundary_enabled=use_boundary_ && boundary_connected_ && boundary_valid_;
    nav_msgs::OccupancyGrid combined=lidar_grid_, boundary=lidar_grid_;
    combined.header.seq=++sequence_; boundary.header=combined.header;
    boundary.data.assign(combined.data.size(),0);
    const auto boundary_cells=boundary_enabled ? boundary_points_.rasterize(boundary,boundary_buffer_) : 0;
    for (std::size_t i=0;i<combined.data.size();++i)
      if (boundary.data[i]==100) combined.data[i]=100;
    karcher_local_planner::ObstacleGridLayers layers;
    layers.grid=combined; layers.boundary_grid=boundary; layers.boundary_enabled=boundary_enabled;
    layers_pub_.publish(layers);
    boundary_pub_.publish(boundary);
    grid_pub_.publish(combined);
    validity(true);
    std_msgs::String status;
    status.data=last_cloud_status_+"; road_boundary_configured="+std::to_string(use_boundary_)+
        "; road_boundary_connected="+std::to_string(boundary_connected_)+
        "; road_boundary_enabled="+std::to_string(boundary_enabled)+
        "; boundary_mode="+(boundary_enabled ? "mapped_boundary_and_lidar" : "lidar_only")+
        "; boundary_points="+std::to_string(boundary_points_.size())+
        "; boundary_cells="+std::to_string(boundary_cells)+
        "; boundary_buffer_m="+std::to_string(boundary_buffer_)+
        "; boundary_freshness_check=disabled";
    status_pub_.publish(status);
  }
  void boundaryCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    updateBoundaryConnection();
    if (!boundary_connected_) return; // Ignore a queued message after disconnect.
    try {
      boundary_points_.assign(*message,map_frame_,max_input_points_);
      boundary_valid_=true;
      publishLayers(); // Apply map edits even if the next LiDAR update is delayed.
    } catch (const std::exception& exception) {
      boundary_valid_=false; error(std::string("road boundary: ")+exception.what());
    }
  }
  void callback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    const auto begin=Clock::now();
    cloud_valid_=false;
    try {
      if (frame(message->header.frame_id)!=input_frame_)
        throw std::runtime_error("expected "+input_frame_+", received "+message->header.frame_id);
      if (message->header.stamp.isZero()) throw std::runtime_error("cloud stamp is zero");
      const uint16_t endian=1;
      const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
      const uint64_t count=static_cast<uint64_t>(message->width)*message->height;
      if (count>static_cast<uint64_t>(max_input_points_) || !message->point_step ||
          message->is_bigendian!=host_big ||
          static_cast<uint64_t>(message->width)*message->point_step>message->row_step ||
          static_cast<uint64_t>(message->row_step)*message->height>message->data.size())
        throw std::runtime_error("oversized or invalid PointCloud2 layout");
      uint32_t offsets[3];
      for (unsigned axis=0; axis<3; ++axis) {
        bool found=false;
        const std::string name=axis==0?"x":axis==1?"y":"z";
        for (const auto& field:message->fields)
          if (field.name==name && field.datatype==sensor_msgs::PointField::FLOAT32 &&
              field.count==1 && static_cast<uint64_t>(field.offset)+4<=message->point_step) {
            offsets[axis]=field.offset; found=true;
          }
        if (!found) throw std::runtime_error("expected FLOAT32 XYZ fields");
      }
      // Match the actual segmentation range: upstream puts UNCLASSIFIED points
      // outside this range in nonground as well. Never turn those into obstacles.
      double min_range=min_range_, max_range=max_range_;
      ros::param::getCached(segmentation_ns_+"/min_r",min_range);
      ros::param::getCached(segmentation_ns_+"/max_r",max_range);
      // Share the merged preview's exclusion rectangle; keep a defensive
      // grid-stage filter even though the upstream cloud is already masked.
      double self_min_x=self_min_x_, self_max_x=self_max_x_;
      double self_min_y=self_min_y_, self_max_y=self_max_y_;
      bool upstream_mask=false;
      ros::param::getCached(segmentation_ns_+"/self_filter_enabled",upstream_mask);
      if (upstream_mask) {
        ros::param::getCached(segmentation_ns_+"/self_min_x",self_min_x);
        ros::param::getCached(segmentation_ns_+"/self_max_x",self_max_x);
        ros::param::getCached(segmentation_ns_+"/self_min_y",self_min_y);
        ros::param::getCached(segmentation_ns_+"/self_max_y",self_max_y);
      }
      if (!std::isfinite(self_min_x) || !std::isfinite(self_max_x) ||
          !std::isfinite(self_min_y) || !std::isfinite(self_max_y) ||
          self_min_x>=self_max_x || self_min_y>=self_max_y)
        throw std::runtime_error("invalid shared vehicle-return mask");
      if (!std::isfinite(min_range) || !std::isfinite(max_range) ||
          min_range<0 || max_range<=min_range)
        throw std::runtime_error("invalid segmentation range");
      const auto transform=tf_.lookupTransform(map_frame_,input_frame_,message->header.stamp,
                                               ros::Duration(tf_wait_));
      tf2::Transform to_map;
      tf2::fromMsg(transform.transform,to_map);
      const auto& q=to_map.getRotation();
      if (!std::isfinite(q.length2()) || q.length2()<1e-12 ||
          !std::isfinite(to_map.getOrigin().x()) || !std::isfinite(to_map.getOrigin().y()) ||
          !std::isfinite(to_map.getOrigin().z())) throw std::runtime_error("invalid map TF");
      to_map.setRotation(q.normalized());
      double roll,pitch,heading;
      tf2::Matrix3x3(to_map.getRotation()).getRPY(roll,pitch,heading);
      if (!std::isfinite(heading)) throw std::runtime_error("invalid vehicle heading");
      const double c=std::cos(heading), s=std::sin(heading);
      // The obstacle ceiling is always measured in base_link, independently
      // of the map's absolute altitude and the grid's RViz display offset.
      tf2::Transform to_base;
      to_base.setIdentity();
      if (input_frame_!="base_link") {
        const auto height_tf=tf_.lookupTransform("base_link",input_frame_,message->header.stamp,
                                                 ros::Duration(tf_wait_));
        tf2::fromMsg(height_tf.transform,to_base);
        const auto rotation=to_base.getRotation();
        if (!std::isfinite(rotation.length2()) || rotation.length2()<1e-12 ||
            !std::isfinite(to_base.getOrigin().x()) || !std::isfinite(to_base.getOrigin().y()) ||
            !std::isfinite(to_base.getOrigin().z())) throw std::runtime_error("invalid base_link height TF");
        to_base.setRotation(rotation.normalized());
      }
      // Flatten roll/pitch: the window follows vehicle yaw but stays horizontal
      // in map. Freeze its origin and orientation at the cloud acquisition time.
      const double window_min_x=-rear_distance_-resolution_;
      const double window_min_y=-right_distance_-resolution_;
      nav_msgs::OccupancyGrid grid;
      grid.header=message->header; grid.header.frame_id=map_frame_;
      grid.info.map_load_time=grid.header.stamp;
      grid.info.resolution=resolution_; grid.info.width=width_; grid.info.height=height_;
      // One-cell padding preserves cells/footprints touching a configured edge.
      grid.info.origin.position.x=to_map.getOrigin().x()+c*window_min_x-s*window_min_y;
      grid.info.origin.position.y=to_map.getOrigin().y()+s*window_min_x+c*window_min_y;
      // Keep the map horizontal at base_link height at cloud acquisition time.
      // Only the RViz plane moves; occupancy assignment/collision checks stay XY.
      grid.info.origin.position.z=to_map.getOrigin().z()+z_offset_;
      if (!std::isfinite(grid.info.origin.position.z))
        throw std::runtime_error("invalid grid display height");
      tf2::Quaternion grid_rotation;
      grid_rotation.setRPY(0,0,heading);
      grid.info.origin.orientation=tf2::toMsg(grid_rotation);
      grid.data.assign(static_cast<std::size_t>(width_)*height_,-1);
      // Fresh counts for this cloud only; weak evidence remains unknown.
      std::vector<uint32_t> cell_counts(grid.data.size(),0);
      std::size_t finite_count=0, masked=0, above_height=0, outside=0, cropped=0, used=0, occupied=0;
      for (uint32_t row=0; row<message->height; ++row) {
        const uint8_t* start=message->data.data()+static_cast<std::size_t>(row)*message->row_step;
        for (uint32_t column=0; column<message->width; ++column) {
          const uint8_t* point=start+static_cast<std::size_t>(column)*message->point_step;
          float xyz[3];
          for (unsigned axis=0; axis<3; ++axis) std::memcpy(&xyz[axis],point+offsets[axis],4);
          if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
          ++finite_count;
          // Deliberately no Z condition: the whole vertical prism is excluded.
          if (xyz[0]>=self_min_x && xyz[0]<=self_max_x &&
              xyz[1]>=self_min_y && xyz[1]<=self_max_y) { ++masked; continue; }
          const double obstacle_z=input_frame_=="base_link" ? xyz[2] :
              (to_base*tf2::Vector3(xyz[0],xyz[1],xyz[2])).z();
          if (!std::isfinite(obstacle_z)) throw std::runtime_error("nonfinite base_link point height");
          if (obstacle_z>max_obstacle_z_) { ++above_height; continue; }
          const double range=std::hypot(xyz[0],xyz[1]);
          if (range<=min_range || range>max_range) { ++outside; continue; }
          const auto mapped=to_map*tf2::Vector3(xyz[0],xyz[1],xyz[2]);
          // Coordinates in the horizontal, vehicle-heading-aligned window.
          // Apply full point TF first so roll/pitch do not tilt the map plane.
          const double dx=mapped.x()-to_map.getOrigin().x();
          const double dy=mapped.y()-to_map.getOrigin().y();
          const double local_x=c*dx+s*dy, local_y=-s*dx+c*dy;
          if (!std::isfinite(local_x) || !std::isfinite(local_y))
            throw std::runtime_error("nonfinite transformed grid point");
          // Segmentation still covers 30 m radially. Deliberate window cropping
          // is normal, not a perception fault or a reason to invalidate the grid.
          if (local_x < -rear_distance_ || local_x > forward_distance_ ||
              local_y < -right_distance_ || local_y > left_distance_)
            { ++cropped; continue; }
          const double gx=(local_x-window_min_x)/resolution_;
          const double gy=(local_y-window_min_y)/resolution_;
          if (!std::isfinite(gx) || !std::isfinite(gy) ||
              gx<0 || gy<0 || gx>=width_ || gy>=height_)
            throw std::runtime_error("point inside window failed grid indexing");
          const int x=static_cast<int>(std::floor(gx)),y=static_cast<int>(std::floor(gy));
          const std::size_t index=static_cast<std::size_t>(y)*width_+x;
          auto& hits=cell_counts[index];
          // Saturate at the threshold and count each occupied cell once.
          if (hits<static_cast<uint32_t>(min_points_per_cell_) &&
              ++hits==static_cast<uint32_t>(min_points_per_cell_)) {
            grid.data[index]=100; ++occupied;
          }
          ++used;
        }
      }
      // An empty classified nonground cloud is legitimate: all input was ground.
      if (count && !finite_count) throw std::runtime_error("no finite input points");
      std::ostringstream text;
      text<<"OBSTACLE GRID; input="<<count<<"; finite="<<finite_count<<"; self_masked="<<masked
          <<"; above_height="<<above_height<<"; max_obstacle_z_m="<<max_obstacle_z_<<"; height_frame=base_link"
          <<"; outside_segmentation="<<outside<<"; used="<<used<<"; occupied_cells="<<occupied
          <<"; outside_window="<<cropped<<"; width_cells="<<width_<<"; height_cells="<<height_
          <<"; forward_m="<<forward_distance_<<"; rear_m="<<rear_distance_
          <<"; left_m="<<left_distance_<<"; right_m="<<right_distance_
          <<"; grid_yaw_rad="<<heading<<"; freshness_check=disabled"
          <<"; min_points_per_cell="<<min_points_per_cell_
          <<"; grid_z_m="<<grid.info.origin.position.z<<"; z_offset_m="<<z_offset_
          <<"; processing_ms="<<std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
      lidar_grid_=std::move(grid); have_grid_=true; cloud_valid_=true;
      last_cloud_status_=text.str();
      publishLayers();
    } catch (const std::exception& exception) { error(exception.what()); }
  }
public:
  NongroundObstacleGrid() {
    std::string topic, boundary_topic;
    private_.param("use_road_boundary",use_boundary_,true);
    private_.param<std::string>("road_boundary_topic",boundary_topic,"/Road_Boundary");
    private_.param("road_boundary_buffer",boundary_buffer_,0.10);
    if (!std::isfinite(boundary_buffer_) || boundary_buffer_<0 || boundary_buffer_>2 || boundary_topic.empty())
      throw std::runtime_error("invalid road boundary configuration");
    private_.param<std::string>("cloud_topic",topic,"/patchworkpp/merged/nonground");
    private_.param<std::string>("input_frame",input_frame_,"base_link");
    private_.param<std::string>("map_frame",map_frame_,"map");
    private_.param<std::string>("segmentation_namespace",segmentation_ns_,"/patchworkpp/merged");
    input_frame_=frame(input_frame_); map_frame_=frame(map_frame_);
    private_.param("resolution",resolution_,0.1);
    private_.param("z_offset",z_offset_,0.0);
    private_.param("max_obstacle_z",max_obstacle_z_,1.75);
    private_.param("forward_distance",forward_distance_,30.0);
    private_.param("rear_distance",rear_distance_,3.0);
    private_.param("left_distance",left_distance_,30.0);
    private_.param("right_distance",right_distance_,30.0);
    private_.param("min_range",min_range_,0.5); private_.param("max_range",max_range_,30.0);
    private_.param("tf_wait",tf_wait_,0.05);
    private_.param("self_min_x",self_min_x_,-1.2); private_.param("self_max_x",self_max_x_,2.8);
    private_.param("self_min_y",self_min_y_,-0.9); private_.param("self_max_y",self_max_y_,0.9);
    private_.param("max_input_points",max_input_points_,2000000);
    private_.param("min_points_per_cell",min_points_per_cell_,2);
    private_.param("max_grid_cells",max_grid_cells_,500000);
    for (const double value:{resolution_,forward_distance_,rear_distance_,left_distance_,right_distance_,
                             min_range_,max_range_,tf_wait_,z_offset_,max_obstacle_z_,
                             self_min_x_,self_max_x_,self_min_y_,self_max_y_})
      if (!std::isfinite(value)) throw std::runtime_error("nonfinite grid configuration");
    for (const double value:{forward_distance_,rear_distance_,left_distance_,right_distance_})
      if (value<=0 || value>60) throw std::runtime_error("grid distances must be in (0,60] metres");
    if (input_frame_.empty() || map_frame_.empty() || segmentation_ns_.empty() ||
        resolution_<0.05 || resolution_>0.5 ||
        max_obstacle_z_<=0 ||
        tf_wait_<0 || tf_wait_>0.2 ||
        min_range_<0 || max_range_<=min_range_ ||
        self_min_x_>=self_max_x_ || self_min_y_>=self_max_y_ ||
        max_input_points_<1 || max_input_points_>5000000 ||
        max_grid_cells_<1 || max_grid_cells_>1000000 ||
        min_points_per_cell_<1 || min_points_per_cell_>max_input_points_)
      throw std::runtime_error("invalid/budget-exceeding grid configuration");
    width_=static_cast<unsigned>(std::ceil((forward_distance_+rear_distance_)/resolution_))+2;
    height_=static_cast<unsigned>(std::ceil((left_distance_+right_distance_)/resolution_))+2;
    if (static_cast<uint64_t>(width_)*height_>static_cast<uint64_t>(max_grid_cells_))
      throw std::runtime_error("grid exceeds configured cell budget");
    grid_pub_=private_.advertise<nav_msgs::OccupancyGrid>("grid",1,true);
    boundary_pub_=private_.advertise<nav_msgs::OccupancyGrid>("boundary_grid",1,true);
    layers_pub_=private_.advertise<karcher_local_planner::ObstacleGridLayers>("layers",1,true);
    valid_pub_=private_.advertise<std_msgs::Bool>("valid",1,true);
    status_pub_=private_.advertise<std_msgs::String>("status",1,true);
    validity(false);
    cloud_sub_=nh_.subscribe(topic,1,&NongroundObstacleGrid::callback,this);
    if (use_boundary_) {
      boundary_sub_=nh_.subscribe(boundary_topic,1,&NongroundObstacleGrid::boundaryCallback,this);
      // Connectivity only: static boundary messages retain no freshness timeout.
      // Refresh cached layers on disconnect even if LiDAR has not updated yet.
      boundary_connection_timer_=nh_.createWallTimer(ros::WallDuration(0.1),
          [this](const ros::WallTimerEvent&) {
            if (updateBoundaryConnection()) publishLayers();
          });
    }
    ROS_INFO("Shared obstacle grid: %s -> ~grid, %.2f m cells, >=%d points/cell; base_link z <= %.2f m",
             topic.c_str(),resolution_,min_points_per_cell_,max_obstacle_z_);
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"local_obstacles");
  try { NongroundObstacleGrid node; ros::spin(); }
  catch (const std::exception& exception) { ROS_FATAL("Obstacle grid startup: %s",exception.what()); return 1; }
  return 0;
}

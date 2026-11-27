/** path_tracker_node.hpp
 *
 * Copyright (C) 2024 Shuo SUN & Advanced Robotics Center, National University of Singapore
 *
 * MIT License
 *
 * Declarations for PathTrackerNode class
 */

#ifndef PATH_TRACKER_NODE_H_
#define PATH_TRACKER_NODE_H_

#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <chrono>

#include <ros/ros.h>
#include <ros/console.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/Joy.h>
#include <karcher_local_planner/CollisionStatus.h>
#include <karcher_local_planner/TrackerCommand.h>
#include <karcher_local_planner/force_forward_gate.hpp>
#include <karcher_local_planner/temporary_stop_gate.hpp>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <karcher_local_planner/RouteState.h>
#include <karcher_local_planner/spliced_route.hpp>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <nav_msgs/Path.h>

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>

#include <tf2/convert.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <path_tracker/path_trackerConfig.h>

#include "path_tracker/speed_controller.hpp"

namespace path_tracker
{

class PathTrackerNode
{
 public:
  PathTrackerNode();
  virtual ~PathTrackerNode() {};

 private:
  void robotOdomCallback(const nav_msgs::Odometry::ConstPtr& odom);
  void goalPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& goal_pose);
  void globalPathCallback(const nav_msgs::Path::ConstPtr& path);
  void managerPathCallback(const nav_msgs::Path::ConstPtr& path);
  bool selectPath(std::string& reason, bool allow_obstacle_hold=false);
  bool prepareRoute(std::string& reason);
  bool updateControlPose(std::string& reason);
  void routeStateCallback(const karcher_local_planner::RouteState::ConstPtr& state);
  void speedCallback(const std_msgs::Float32::ConstPtr& msg);
  void speedLimitCallback(const std_msgs::Float32::ConstPtr& msg);
  void modeCallback(const std_msgs::Int32::ConstPtr& msg);
  void timerCallback(const ros::TimerEvent&);
  void publishPIDDebug(double velocity, double command);
  void joyCallback(const sensor_msgs::Joy::ConstPtr& msg);
  void collisionStatusCallback(const karcher_local_planner::CollisionStatus::ConstPtr& msg);
  void nonObstacleLimitCallback(const std_msgs::Float32::ConstPtr& msg);
  void interactionCallback(const std_msgs::Int32::ConstPtr& msg);
  bool globalSteering(geometry_msgs::Pose& goal,nav_msgs::Path& path);
  bool managerOperationalHold() const;
  bool safetyFresh() const;
  double secondsNow() const;

  tf2::Transform convertPoseToTransform(const geometry_msgs::Pose& pose);
  double computeStanelyControl(const double heading_error, const double cross_track_error, const double velocity);
  geometry_msgs::Twist computeControlOutputs(const nav_msgs::Odometry& odom_robot, const geometry_msgs::Pose& pose_goal, double dt);

  // ROS declaration
  ros::NodeHandle nh_;
  ros::Timer timer_;
  ros::Subscriber sub_robot_odom_;
  ros::Subscriber sub_robot_speed_;
  ros::Subscriber sub_global_path_;
  ros::Subscriber sub_route_state_;
  ros::Subscriber sub_manager_path_;
  ros::Subscriber sub_speed_limit_;
  ros::Subscriber sub_mode_;
  ros::Publisher pub_cmd_vel_;
  ros::Publisher pub_current_speed_;
  ros::Publisher pub_target_speed_;
  ros::Publisher pub_pid_debug_;
  ros::Publisher pub_target_speed_kmh_;
  ros::Publisher pub_speed_limit_kmh_;
  ros::Publisher pub_active_path_;
  ros::Publisher pub_path_source_;
  ros::Publisher pub_path_status_;
  ros::Subscriber sub_joy_, sub_collision_status_, sub_non_obstacle_, sub_interaction_;
  ros::Publisher pub_drive_command_, pub_force_active_, pub_force_status_, pub_force_limit_, pub_steering_path_;
  control::ForceForwardGate force_gate_;
  control::TemporaryStopGate temporary_stop_gate_;
  ros::Publisher pub_temporary_stop_active_, pub_temporary_stop_status_;
  bool temporary_stop_active_{false};
  int temporary_stop_button_{1};
  karcher_local_planner::CollisionStatus collision_status_;
  std::chrono::steady_clock::time_point collision_received_{}, mode_received_{}, limit_received_{}, non_obstacle_received_{};
  bool force_active_{false}, steering_goal_valid_{false};
  bool global_steering_progress_valid_{false}, global_steering_at_end_{false};
  double global_steering_progress_{0}, force_speed_{1.75}, force_joy_timeout_{0.3}, safety_timeout_{1.0};
  std::size_t steering_global_revision_{0};
  int force_button_{0}, cancel_button_{1}, brake_axis_{2}, brake_button_{-1};
  int interaction_state_{-1};
  double non_obstacle_limit_{0}, control_speed_limit_{0};
  std::string force_status_;

  tf2_ros::Buffer tf2_buffer_;
  tf2_ros::TransformListener tf2_listener_;
  tf2_ros::TransformBroadcaster tf2_bcaster_;
  dynamic_reconfigure::Server<path_tracker::path_trackerConfig> server;
  dynamic_reconfigure::Server<path_tracker::path_trackerConfig>::CallbackType f;



  // Robot pose
  std::string world_frame_;
  std::string robot_frame_;
  nav_msgs::Odometry odom_world_robot_;
  bool control_pose_valid_{false};
  double last_steering_command_{0.0};
  geometry_msgs::Pose pose_world_goal_;

  // Local working window derived only from a cached full route.
  nav_msgs::Path local_path_;
  nav_msgs::Path original_path_, manager_path_;
  bool original_path_valid_{false}, manager_path_valid_{false}, manager_at_end_{false};
  bool selected_path_valid_{false};
  int selected_path_source_{-1};
  preview::Route global_route_, manager_route_;
  karcher_local_planner::RouteState route_state_;
  bool have_route_state_{false}, have_route_progress_{false};
  double route_progress_{0.0}, forward_window_distance_{15.0};
  std::size_t global_revision_{0}, manager_revision_{0}, projected_revision_{0};
  std::size_t manager_generation_{0}, manager_switch_generation_{0};
  std::chrono::steady_clock::time_point manager_received_;
  double manager_path_timeout_, manager_tf_timeout_, manager_tracking_error_, global_tracking_error_;
  double manager_lookahead_distance_, manager_endpoint_distance_;
  double global_endpoint_brake_distance_{5.0}, global_remaining_distance_{-1.0};
  bool global_endpoint_braking_{false};
  std::string path_status_;
  double target_speed_{0.0};
  double current_speed_{0.0};
  double speed_limit_{0.0};  // Wait for /speed_limit before allowing forward motion.
  double loop_rate_hz_;
  int mode_state_{0};
  bool have_speed_{false};
  bool have_control_time_{false};
  bool timing_reset_{true};
  double elapsed_dt_{0.0};
  std::chrono::steady_clock::time_point last_control_time_;
  std::chrono::steady_clock::time_point last_speed_receive_;
  ros::Time speed_stamp_;


  

  // Controllers
  control::SpeedController speed_controller_;
};

} // namespace path_tracker

#endif // PATH_TRACKER_NODE_H_

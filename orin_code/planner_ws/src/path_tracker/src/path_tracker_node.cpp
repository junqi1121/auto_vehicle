/** path_tracker_node.cpp
 *
 * Copyright (C) 2024 Shuo SUN & Advanced Robotics Center, National University of Singapore
 *
 * MIT License
 *
 * ROS Node for robot to track a given path
 */

#include "path_tracker/math_utils.hpp"
#include "path_tracker/path_tracker_node.hpp"
#include <xmlrpcpp/XmlRpcValue.h>
#include <stdexcept>
#include <limits>


namespace path_tracker
{

// Dynamic Parameters
bool PARAMS_UPDATED;
int LOOK_AHEAD_WP_NUM;
int PATH_SOURCE = 1;
double PID_Kp, PID_Ki, PID_Kd;
double INTEGRAL_OUTPUT_LIMIT, OVERSPEED_ENTER_MARGIN, OVERSPEED_EXIT_MARGIN, PID_MAX_DT;
double ACCEL_MAX, TANH_GAIN;  // Legacy brake tuning only.
control::SpeedSettings SPEED_SETTINGS;
double FEEDBACK_TIMEOUT = 1.0;
double STANLEY_A, STANLEY_K;

// Curvature
double K_GAIN;
double MAX_SPEED;
double MIN_SPEED;

// Validate once when a path arrives. Geometry is always in the map frame.
bool validPath(const nav_msgs::Path& path)
{
  auto frame = [](std::string value) {
    while (!value.empty() && value.front() == '/') value.erase(0, 1);
    return value;
  };
  if (frame(path.header.frame_id) != "map" || path.poses.size() < 2 || path.poses.size() > 50000)
    return false;
  double length = 0.0;
  for (std::size_t i = 0; i < path.poses.size(); ++i)
  {
    const auto& p = path.poses[i];
    const auto& q = p.pose.orientation;
    const double q2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if ((!p.header.frame_id.empty() && frame(p.header.frame_id) != "map") ||
        !std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y) ||
        !std::isfinite(p.pose.position.z) || !std::isfinite(q2) || q2 < 1e-12) return false;
    if (i) length += std::hypot(p.pose.position.x-path.poses[i-1].pose.position.x,
                                p.pose.position.y-path.poses[i-1].pose.position.y);
  }
  return std::isfinite(length) && length > 0.001;
}


// 计算两点间的2D距离
inline double dist2D(const geometry_msgs::PoseStamped& p1,
                     const geometry_msgs::PoseStamped& p2)
{
  const double dx = p1.pose.position.x - p2.pose.position.x;
  const double dy = p1.pose.position.y - p2.pose.position.y;
  return std::sqrt(dx*dx + dy*dy);
}

// 使用三点拟合圆，估计2D曲率 κ = 1/R
// 如果三点几乎共线，则返回 0
double computeCurvature3pt(const geometry_msgs::PoseStamped& p1,
                           const geometry_msgs::PoseStamped& p2,
                           const geometry_msgs::PoseStamped& p3)
{
  const double a = dist2D(p2, p3);
  const double b = dist2D(p1, p3);
  const double c = dist2D(p1, p2);

  const double s = 0.5 * (a + b + c);
  const double area2 = s * (s - a) * (s - b) * (s - c);  // 4 * area^2

  if (area2 <= 1e-8) {
    // 三点几乎共线，曲率近似为0
    return 0.0;
  }

  const double area = std::sqrt(area2);          // 2 * area
  const double R = (a * b * c) / (4.0 * (area)); // 圆半径
  if (R < 1e-6) {
    return 0.0;
  }

  return 1.0 / R;  // 曲率 κ = 1/R
}

// 根据局部路径曲率动态调整目标速度
// max_speed: 直线时的最高速度
// min_speed: 弯道时的最低速度
// gain     : 曲率映射的“灵敏度”系数
double computeTargetSpeedFromPath(const nav_msgs::Path& local_path,
                                  double max_speed,
                                  double min_speed,
                                  double gain,
                                  bool legacy_endpoint = true)
{
  // If we are reaching end point, slow down to zero
  if (local_path.poses.size() < 2 || (legacy_endpoint && local_path.poses.size() <= 20)) {
    return -1.0;
  }

  // Measure arc length in XY so curvature depends on metres, not waypoint
  // density. Preserved polyline corners otherwise become artificial spikes
  // when the working path is densified to roughly 0.2 m spacing.
  preview::Route curve;
  for (const auto& pose:local_path.poses) {
    const preview::Point point{pose.pose.position.x,pose.pose.position.y};
    if (curve.p.empty() || preview::norm(point-curve.p.back())>1e-6)
      curve.p.push_back(point);
  }
  if (curve.p.size()<2) return -1.0;
  curve.measure();
  constexpr double curvature_half_span=1.0; // 1 m before AND after the centre.
  constexpr double curvature_sample_step=0.1;
  // A terminal window shorter than 2 m uses its full available length rather
  // than ignoring a bend or repeatedly clamping samples to the same endpoint.
  const double span=std::min(curvature_half_span,curve.s.back()/2.0);
  const double begin=span,end=curve.s.back()-span;
  const int intervals=static_cast<int>(std::ceil((end-begin)/curvature_sample_step));
  const auto at=[&](double distance) {
    const auto point=curve.at(distance).p;
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x=point.x; pose.pose.position.y=point.y;
    return pose;
  };
  double max_k=0.0;
  for (int i=0;i<=intervals;++i) {
    const double centre=intervals ? begin+(end-begin)*i/intervals : begin;
    const double kappa=computeCurvature3pt(at(centre-span),at(centre),at(centre+span));
    max_k=std::max(max_k,std::fabs(kappa));
  }

  // 简单映射：曲率越大 -> 速度越低
  // 例如 v = max_speed / (1 + gain * κ)
  double v = max_speed / (1.0 + gain * std::fabs(max_k));

  // 速度限幅
  v = std::min(v, max_speed);
  v = std::max(v, min_speed);

  return v;
}

void dynamicParamCallback(path_tracker::path_trackerConfig& config, uint32_t level)
{
  // Reject nonfinite live edits before they can enter a command calculation.
  const auto finite = [](double& value, double fallback) {
    if (!std::isfinite(value)) value = fallback;
  };
  finite(config.PID_Kp, 0.5); finite(config.PID_Ki, 0.01); finite(config.PID_Kd, 0.0);
  finite(config.integral_output_limit, 0.1);
  finite(config.accel_max, 3.0); finite(config.tanh_gain, 2.5);
  finite(config.overspeed_enter_margin, 0.2); finite(config.overspeed_exit_margin, 0.05);
  finite(config.pid_max_dt, 0.25); finite(config.feedback_timeout, 1.0);
  finite(config.speed_Kp, 4.0); finite(config.speed_Ki, 0.0); finite(config.speed_Kd, 0.0);
  finite(config.speed_integral_limit_percent, 5.0); finite(config.speed_correction_limit_percent, 10.0);
  finite(config.reference_accel, 0.2); finite(config.reference_decel, 1.5);
  finite(config.throttle_rise_percent_per_second, 20.0);
  finite(config.throttle_fall_percent_per_second, 100.0);
  finite(config.turn_brake_limit_percent, 50.0); finite(config.turn_brake_Kp, 40.0);
  finite(config.turn_brake_enter_margin, 0.3); finite(config.turn_brake_exit_margin, 0.1);
  config.turn_brake_exit_margin=std::min(config.turn_brake_exit_margin,
                                       0.99*config.turn_brake_enter_margin);
  finite(config.max_speed, 3.5); finite(config.min_speed, 0.5); finite(config.k_gain, 5.0);
  finite(config.stanley_A, 0.8); finite(config.stanley_K, 0.17);
  // Existing normalized PID settings now apply only to the legacy brake branch.
  PID_Kp = config.PID_Kp;
  PID_Ki = config.PID_Ki;
  PID_Kd = config.PID_Kd;
  INTEGRAL_OUTPUT_LIMIT = config.integral_output_limit;
  OVERSPEED_ENTER_MARGIN = config.overspeed_enter_margin;
  // Keep a strictly positive hysteresis band, including live parameter edits.
  config.overspeed_exit_margin = std::min(config.overspeed_exit_margin,
                                        0.99 * config.overspeed_enter_margin);
  OVERSPEED_EXIT_MARGIN = config.overspeed_exit_margin;
  PID_MAX_DT = config.pid_max_dt;

  // Legacy brake mapping. Positive traction uses final percentage units.
  ACCEL_MAX = config.accel_max;
  TANH_GAIN = config.tanh_gain;
  SPEED_SETTINGS.kp = config.speed_Kp;
  SPEED_SETTINGS.ki = config.speed_Ki;
  SPEED_SETTINGS.kd = config.speed_Kd;
  SPEED_SETTINGS.integral_limit = config.speed_integral_limit_percent;
  SPEED_SETTINGS.correction_limit = config.speed_correction_limit_percent;
  SPEED_SETTINGS.reference_accel = config.reference_accel;
  SPEED_SETTINGS.reference_decel = config.reference_decel;
  SPEED_SETTINGS.throttle_rise = config.throttle_rise_percent_per_second;
  SPEED_SETTINGS.throttle_fall = config.throttle_fall_percent_per_second;
  SPEED_SETTINGS.overspeed_enter = OVERSPEED_ENTER_MARGIN;
  SPEED_SETTINGS.overspeed_exit = OVERSPEED_EXIT_MARGIN;
  SPEED_SETTINGS.max_dt = PID_MAX_DT;
  SPEED_SETTINGS.turn_brake_limit = config.turn_brake_limit_percent;
  SPEED_SETTINGS.turn_brake_kp = config.turn_brake_Kp;
  SPEED_SETTINGS.turn_brake_enter = config.turn_brake_enter_margin;
  SPEED_SETTINGS.turn_brake_exit = config.turn_brake_exit_margin;
  SPEED_SETTINGS.brake_kp = PID_Kp;
  SPEED_SETTINGS.brake_ki = PID_Ki;
  SPEED_SETTINGS.brake_kd = PID_Kd;
  SPEED_SETTINGS.brake_integral_limit = INTEGRAL_OUTPUT_LIMIT;
  SPEED_SETTINGS.brake_output_limit = std::min(ACCEL_MAX, 1.0);
  SPEED_SETTINGS.brake_tanh_gain = TANH_GAIN;
  FEEDBACK_TIMEOUT = config.feedback_timeout;

  // Stanley
  STANLEY_A = config.stanley_A;
  STANLEY_K = config.stanley_K;

  // Curvature
  K_GAIN = config.k_gain;
  MAX_SPEED = config.max_speed;
  MIN_SPEED = config.min_speed;
  
  LOOK_AHEAD_WP_NUM = config.look_ahead_wp_num;
  PATH_SOURCE = config.path_source;
  PARAMS_UPDATED = true;
}

PathTrackerNode::PathTrackerNode() : tf2_listener_(tf2_buffer_)
{
  f = boost::bind(&dynamicParamCallback, _1, _2);
  server.setCallback(f);

  ros::NodeHandle private_nh("~");
  std::string speed_limit_topic;
  private_nh.param<std::string>("speed_limit_topic", speed_limit_topic, "/speed_limit");
  this->sub_speed_limit_ = nh_.subscribe(speed_limit_topic, 1, &PathTrackerNode::speedLimitCallback, this);
  this->sub_mode_ = nh_.subscribe("/mode_state", 1, &PathTrackerNode::modeCallback, this);
  private_nh.param("force_forward_speed",force_speed_,1.75);
  private_nh.param("force_forward_joy_timeout",force_joy_timeout_,0.3);
  private_nh.param("control_safety_timeout",safety_timeout_,1.0);
  private_nh.param("force_forward_button",force_button_,0);
  private_nh.param("force_forward_cancel_button",cancel_button_,1);
  private_nh.param("temporary_stop_button",temporary_stop_button_,1);
  private_nh.param("force_forward_brake_axis",brake_axis_,2);
  private_nh.param("force_forward_brake_button",brake_button_,-1);
  if (!std::isfinite(force_speed_) || force_speed_<=0 || force_speed_>1.75 ||
      !std::isfinite(force_joy_timeout_) || force_joy_timeout_<0.1 || force_joy_timeout_>0.5 ||
      !std::isfinite(safety_timeout_) || safety_timeout_<0.1 || safety_timeout_>1.0 ||
      force_button_<0 || cancel_button_<0 || temporary_stop_button_<0 ||
      temporary_stop_button_==force_button_ || brake_axis_<-1 || brake_button_<-1)
    throw std::runtime_error("invalid force-forward configuration");
  sub_joy_=nh_.subscribe("/joy",1,&PathTrackerNode::joyCallback,this);
  sub_collision_status_=nh_.subscribe("/collision_detector/safety_status",1,&PathTrackerNode::collisionStatusCallback,this);
  sub_non_obstacle_=nh_.subscribe("/speed_limit/non_obstacle",1,&PathTrackerNode::nonObstacleLimitCallback,this);
  sub_interaction_=nh_.subscribe("/interaction/state",1,&PathTrackerNode::interactionCallback,this);
  pub_drive_command_=nh_.advertise<karcher_local_planner::TrackerCommand>("/path_tracker/drive_command",1);
  pub_force_active_=nh_.advertise<std_msgs::Bool>("/force_forward/active",1);
  pub_force_limit_=nh_.advertise<std_msgs::Float32>("/force_forward/speed_limit",1);
  pub_force_status_=nh_.advertise<std_msgs::String>("/force_forward/status",1,true);
  pub_temporary_stop_active_=nh_.advertise<std_msgs::Bool>("/temporary_stop/active",1,true);
  pub_temporary_stop_status_=nh_.advertise<std_msgs::String>("/temporary_stop/status",1,true);
  pub_steering_path_=nh_.advertise<nav_msgs::Path>("/path_tracker/steering_path",1);

  this->sub_robot_odom_ = nh_.subscribe("/odom", 1, &PathTrackerNode::robotOdomCallback, this);
  this->sub_robot_speed_ = nh_.subscribe("/vehicle_speed_kmh", 1, &PathTrackerNode::speedCallback, this);
  std::string global_topic, decision_topic;
  private_nh.param<std::string>("global_path_topic",global_topic,"/path_tracker/planning/global_path");
  private_nh.param<std::string>("manager_decision_topic",decision_topic,"/replan_manager/route_state");
  private_nh.param("forward_window_distance",forward_window_distance_,15.0);
  if (!std::isfinite(forward_window_distance_) || forward_window_distance_<3 || forward_window_distance_>40)
    throw std::runtime_error("invalid route forward window");
  this->sub_global_path_ = nh_.subscribe(global_topic,1,&PathTrackerNode::globalPathCallback,this);
  this->sub_route_state_ = nh_.subscribe(decision_topic,1,&PathTrackerNode::routeStateCallback,this);
  std::string manager_topic;
  private_nh.param<std::string>("manager_path_topic", manager_topic, "/path_plan");
  private_nh.param("manager_path_timeout", manager_path_timeout_, 1.0);
  private_nh.param("manager_tf_timeout", manager_tf_timeout_, 1.0);
  private_nh.param("manager_tracking_error", manager_tracking_error_, 2.0);
  private_nh.param("global_tracking_error", global_tracking_error_, 2.0);
  private_nh.param("manager_lookahead_distance", manager_lookahead_distance_, 0.4);
  private_nh.param("manager_endpoint_distance", manager_endpoint_distance_, 0.25);
  private_nh.param("global_endpoint_brake_distance", global_endpoint_brake_distance_, 5.0);
  if (!std::isfinite(global_endpoint_brake_distance_) || global_endpoint_brake_distance_<=0.0)
    throw std::runtime_error("Global endpoint brake distance must be finite and positive");
  for (double value : {manager_path_timeout_, manager_tf_timeout_, manager_tracking_error_, global_tracking_error_,
                       manager_lookahead_distance_, manager_endpoint_distance_})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::runtime_error("Manager tracking settings must be finite and positive");
  this->sub_manager_path_ = nh_.subscribe(manager_topic, 1, &PathTrackerNode::managerPathCallback, this);
  this->pub_active_path_ = nh_.advertise<nav_msgs::Path>("/path_tracker/planning/active_path", 1, true);
  this->pub_path_source_ = nh_.advertise<std_msgs::Int32>("/path_tracker/path_source", 1, true);
  this->pub_path_status_ = nh_.advertise<std_msgs::String>("/path_tracker/path_status", 1, true);
  this->pub_cmd_vel_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_tracker", 1);
  this->pub_current_speed_ = nh_.advertise<std_msgs::Float32>("/path_tracker/current_speed", 1);
  this->pub_target_speed_ = nh_.advertise<std_msgs::Float32>("/path_tracker/target_speed", 1);
  this->pub_pid_debug_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/path_tracker/pid_debug", 1);
  this->pub_target_speed_kmh_ = nh_.advertise<std_msgs::Float32>("/path_tracker/target_speed_kmh", 1);
  this->pub_speed_limit_kmh_ = nh_.advertise<std_msgs::Float32>("/speed_limit_kmh", 1, true);

  // Initialization
  this->robot_frame_ = "front_link";
  this->world_frame_ = "map";
  // Keep startup commands finite before the first pose/path arrives.
  this->odom_world_robot_.pose.pose.orientation.w = 1.0;
  this->pose_world_goal_.orientation.w = 1.0;

  // The table is loaded by the existing launch; malformed/missing data inhibits drive.
  XmlRpc::XmlRpcValue table;
  std::vector<std::pair<double,double>> points;
  try
  {
    if (!private_nh.getParam("throttle_table", table) || table.getType() != XmlRpc::XmlRpcValue::TypeArray)
      throw std::runtime_error("throttle_table is missing or is not an array");
    const auto numeric = [](XmlRpc::XmlRpcValue& value) -> double {
      if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) return static_cast<double>(value);
      if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) return static_cast<int>(value);
      throw std::runtime_error("table values must be numeric");
    };
    for (int i=0; i<table.size(); ++i)
    {
      if (table[i].getType() != XmlRpc::XmlRpcValue::TypeStruct ||
          !table[i].hasMember("speed_mps") || !table[i].hasMember("throttle_percent"))
        throw std::runtime_error("each table entry needs speed_mps and throttle_percent");
      points.emplace_back(numeric(table[i]["speed_mps"]), numeric(table[i]["throttle_percent"]));
    }
    if (!speed_controller_.setTable(points))
      throw std::runtime_error("table needs at least two finite, positive, increasing speed/command points");
    ROS_INFO("Lookup speed controller: %zu measured points, calibrated maximum %.3f m/s",
             points.size(), speed_controller_.maximumSpeed());
  }
  catch (const std::exception& error)
  {
    speed_controller_.setTable({});
    ROS_ERROR("Throttle table invalid; positive drive disabled: %s", error.what());
  }
  speed_controller_.configure(SPEED_SETTINGS);
  this->loop_rate_hz_ = 20.0;

  double period = 1.0 / std::max(1.0, loop_rate_hz_);
  timer_ = nh_.createTimer(ros::Duration(period),
                            &PathTrackerNode::timerCallback, this);
}

namespace {
preview::Route routeGeometry(const nav_msgs::Path& path) {
  preview::Route route;
  for (const auto& pose:path.poses) {
    const preview::Point p{pose.pose.position.x,pose.pose.position.y};
    if (route.p.empty() || preview::norm(p-route.p.back())>0.001) route.p.push_back(p);
  }
  if (route.p.size()<2) throw std::runtime_error("route has no usable length");
  route.measure(); return route;
}
bool sameGeometry(const preview::Route& a,const preview::Route& b) {
  if (a.p.size()!=b.p.size()) return false;
  for (std::size_t i=0;i<a.p.size();++i)
    if (preview::norm(a.p[i]-b.p[i])>0.001) return false;
  return true;
}
}

void PathTrackerNode::globalPathCallback(const nav_msgs::Path::ConstPtr& path)
{
  original_path_valid_=false;
  if (!validPath(*path)) return;
  try {
    auto route=routeGeometry(*path);
    if (!sameGeometry(route,global_route_)) ++global_revision_;
    global_route_=std::move(route); original_path_=*path; original_path_valid_=true;
  } catch (const std::exception& error) { ROS_WARN_THROTTLE(2,"Global route: %s",error.what()); }
}

void PathTrackerNode::managerPathCallback(const nav_msgs::Path::ConstPtr& path)
{
  // Static geometry deliberately has no freshness timeout.
  manager_path_valid_=false;
  if (!validPath(*path) || path->header.stamp.isZero()) return;
  try {
    auto route=routeGeometry(*path);
    if (path->header.stamp!=manager_path_.header.stamp || !sameGeometry(route,manager_route_))
      ++manager_revision_;
    manager_route_=std::move(route); manager_path_=*path; manager_path_valid_=true;
  } catch (const std::exception& error) { ROS_WARN_THROTTLE(2,"Path plan: %s",error.what()); }
}

void PathTrackerNode::routeStateCallback(const karcher_local_planner::RouteState::ConstPtr& state)
{
  ++manager_generation_; manager_received_=std::chrono::steady_clock::now();
  route_state_=*state; have_route_state_=true;
}

bool PathTrackerNode::updateControlPose(std::string& reason)
{
  control_pose_valid_=false;
  try {
    const auto transform=tf2_buffer_.lookupTransform(world_frame_,robot_frame_,ros::Time(0));
    const double age=(ros::Time::now()-transform.header.stamp).toSec();
    if (!transform.header.stamp.isZero() && (age < -0.2 || age > manager_tf_timeout_))
      throw std::runtime_error("stale localization TF");
    const auto& position=transform.transform.translation;
    if (!preview::finite({position.x,position.y}) || !std::isfinite(position.z))
      throw std::runtime_error("invalid localization TF");
    preview::yaw(transform.transform.rotation);
    // This exact snapshot is used by route matching AND steering this cycle.
    // Odometry callbacks update speed only; they cannot overwrite this pose.
    odom_world_robot_.header=transform.header;
    odom_world_robot_.child_frame_id=robot_frame_;
    odom_world_robot_.pose.pose.position.x=position.x;
    odom_world_robot_.pose.pose.position.y=position.y;
    odom_world_robot_.pose.pose.position.z=position.z;
    odom_world_robot_.pose.pose.orientation=transform.transform.rotation;
    control_pose_valid_=true;
    return true;
  } catch (const std::exception& error) {
    reason=std::string("localization hold: ")+error.what(); return false;
  }
}

bool PathTrackerNode::prepareRoute(std::string& reason)
{
  try {
    const auto& route=PATH_SOURCE==0 ? global_route_ : manager_route_;
    // The original global route can be acquired from a lateral offset. Managed
    // ORIGINAL state is also global tracking; committed routes use their own bound.
    const bool original_global=PATH_SOURCE==0 || (PATH_SOURCE==1 && route_state_.state==0);
    const double tracking_error=original_global ? global_tracking_error_ : manager_tracking_error_;
    const std::size_t revision=PATH_SOURCE==0 ? global_revision_ : manager_revision_;
    if (revision!=projected_revision_) { projected_revision_=revision; have_route_progress_=false; }
    if (!control_pose_valid_) throw std::runtime_error("no fresh control-cycle TF pose");
    const auto& pose=odom_world_robot_.pose.pose;
    const preview::Point position{pose.position.x,pose.position.y};
    const double heading=preview::yaw(pose.orientation);
    // On a new managed route, use its matched heartbeat progress as the initial
    // branch anchor. Subsequent searches remain bounded and progress monotonic.
    if (!have_route_progress_ && PATH_SOURCE==1) {
      if (!std::isfinite(route_state_.progress) || route_state_.progress<0 ||
          route_state_.progress>route.s.back()+0.5) throw std::runtime_error("invalid route progress anchor");
      route_progress_=preview::clamp(route_state_.progress,0,route.s.back());
      have_route_progress_=true;
    }
    if (!have_route_progress_ && PATH_SOURCE==0 && have_route_state_ && !route_state_.hold &&
        std::chrono::duration<double>(std::chrono::steady_clock::now()-manager_received_).count()<=manager_path_timeout_ &&
        std::isfinite(route_state_.global_progress) && route_state_.global_progress>=0 &&
        route_state_.global_progress<=route.s.back()) {
      const auto anchor=route.project(position,std::max(0.0,route_state_.global_progress-1),
          route_state_.global_progress+30,heading,true);
      if (anchor.distance<=global_tracking_error_) {
        route_progress_=anchor.s; have_route_progress_=true;
      }
    }
    const auto current=route.project(position,have_route_progress_?std::max(0.0,route_progress_-1):0,
        have_route_progress_?route_progress_+30:route.s.back(),heading,true);
    if (!std::isfinite(current.distance) || current.distance>tracking_error)
      throw std::runtime_error("off selected full route / wrong heading");
    route_progress_=have_route_progress_ ? std::max(route_progress_,current.s) : current.s;
    have_route_progress_=true;
    const double remaining=route.s.back()-route_progress_;
    // Arc length on the FULL original route, never distance to the final
    // waypoint or the end of the short working window. A loop can pass
    // close to its destination long before it has completed.
    global_remaining_distance_=original_global ? remaining : -1.0;
    global_endpoint_braking_=original_global && remaining<=global_endpoint_brake_distance_;
    manager_at_end_=remaining<=manager_endpoint_distance_;
    const auto working=preview::routeSlice(route,route_progress_,
        std::min(route.s.back(),route_progress_+forward_window_distance_),0.2);
    if (working.p.size()<2) throw std::runtime_error("route endpoint reached");
    local_path_.header.frame_id=world_frame_; local_path_.header.stamp=ros::Time::now();
    for (std::size_t i=0;i<working.p.size();++i) {
      geometry_msgs::PoseStamped p; p.header=local_path_.header;
      p.pose.position.x=working.p[i].x; p.pose.position.y=working.p[i].y;
      tf2::Quaternion q; q.setRPY(0,0,working.at(working.s[i]).heading);
      p.pose.orientation=tf2::toMsg(q); local_path_.poses.push_back(p);
    }
    const auto goal=route.at(std::min(route.s.back(),route_progress_+manager_lookahead_distance_));
    pose_world_goal_.position.x=goal.p.x; pose_world_goal_.position.y=goal.p.y; pose_world_goal_.position.z=0;
    tf2::Quaternion q; q.setRPY(0,0,goal.heading); pose_world_goal_.orientation=tf2::toMsg(q);
    reason=global_endpoint_braking_ ? "global route end: active braking (zero speed target)" :
        manager_at_end_ ? "global destination: braking" :
        (PATH_SOURCE==0 ? "following original global route" : "following frozen /path_plan");
    return true;
  } catch (const std::exception& error) { reason=std::string("route hold: ")+error.what(); return false; }
}

bool PathTrackerNode::selectPath(std::string& reason, bool allow_obstacle_hold)
{
  local_path_=nav_msgs::Path(); local_path_.header.frame_id=world_frame_;
  local_path_.header.stamp=ros::Time::now(); manager_at_end_=false;
  if (selected_path_source_!=PATH_SOURCE) {
    selected_path_source_=PATH_SOURCE; manager_switch_generation_=manager_generation_;
    have_route_progress_=false; projected_revision_=0;
    speed_controller_.reset(); have_control_time_=false;
    ROS_WARN("Tracker path_source=%d (%s)",PATH_SOURCE,PATH_SOURCE==0?"original global":"managed path_plan");
  }
  if (PATH_SOURCE==0) {
    if (!original_path_valid_) { reason="waiting for original global route"; return false; }
    return prepareRoute(reason);
  }
  if (PATH_SOURCE!=1) { reason="invalid path_source: braking"; return false; }
  if (!have_route_state_ || manager_generation_<=manager_switch_generation_) {
    reason="waiting for manager decision after source switch"; return false;
  }
  const double age=(ros::Time::now()-route_state_.header.stamp).toSec();
  if (std::chrono::duration<double>(std::chrono::steady_clock::now()-manager_received_).count()>manager_path_timeout_ ||
      route_state_.header.stamp.isZero() || age < -0.2 || age>manager_path_timeout_) {
    reason="manager heartbeat expired: braking"; return false;
  }
  if (route_state_.state>2 ||
      (route_state_.hold && !(allow_obstacle_hold && managerOperationalHold()))) {
    reason="manager hold: braking"; return false;
  }
  if (!manager_path_valid_ || route_state_.route_id==0 ||
      route_state_.route_stamp!=manager_path_.header.stamp) {
    reason="waiting for matching /path_plan geometry and decision"; return false;
  }
  return prepareRoute(reason);
}

void PathTrackerNode::robotOdomCallback(const nav_msgs::Odometry::ConstPtr& odom)
{
  last_speed_receive_ = std::chrono::steady_clock::now();
  speed_stamp_ = odom->header.stamp.isZero() ? ros::Time::now() : odom->header.stamp;
  // Speed feedback only. The control timer owns the TF pose snapshot.
  // Stitch the velocity info from odom data
  this->odom_world_robot_.twist = odom->twist;
  this->current_speed_ = odom->twist.twist.linear.x;
  this->have_speed_ = std::isfinite(odom->twist.twist.linear.x) &&
                      std::isfinite(odom->twist.twist.linear.y) &&
                      std::isfinite(odom->twist.twist.linear.z);

  return;
}

void PathTrackerNode::speedCallback(const std_msgs::Float32::ConstPtr& msg)
{
  // // Get the robot pose in "map" frame from TF
  // try{
  //   geometry_msgs::TransformStamped tf_msg;
  //   nav_msgs::Odometry odom_robot;
  //   tf_msg = tf2_buffer_.lookupTransform(this->world_frame_, this->robot_frame_, ros::Time(0), ros::Duration(1.0));
  //   odom_robot.header.stamp = tf_msg.header.stamp;
  //   odom_robot.header.frame_id = this->world_frame_;
  //   odom_robot.child_frame_id = this->robot_frame_;
    
  //   odom_robot.pose.pose.position.x = tf_msg.transform.translation.x;
  //   odom_robot.pose.pose.position.y = tf_msg.transform.translation.y;
  //   odom_robot.pose.pose.position.z = tf_msg.transform.translation.z;

  //   odom_robot.pose.pose.orientation = tf_msg.transform.rotation;
  //   this->odom_world_robot_ = odom_robot;
  //   // ROS_INFO_THROTTLE(1.0, "PathTracker: map -> front_link get");
  // }
  // catch(tf2::TransformException &ex){
  //   ROS_WARN_THROTTLE(1.0, "TF NOT AVAILABLE, DONGEN PLS CHECK");
  // }

  // // Stitch the velocity info from odom data

  // this->odom_world_robot_.twist.twist.linear.x = msg->data;
  
  // this->current_speed_ = msg->data;

  return;
}

void PathTrackerNode::speedLimitCallback(const std_msgs::Float32::ConstPtr& msg)
{
  double limit = msg->data;
  if (!std::isfinite(limit) || limit < 0.0)
  {
    ROS_WARN_THROTTLE(5.0, "Invalid speed limit; using 0 m/s");
    limit = 0.0;
  }
  limit_received_=std::chrono::steady_clock::now();
  if (!force_active_ && (this->speed_limit_ <= 0.0) != (limit <= 0.0))
  {
    this->speed_controller_.reset();
    this->have_control_time_ = false;
  }
  this->speed_limit_ = limit;
  std_msgs::Float32 display_limit;
  display_limit.data = limit * 3.6;
  this->pub_speed_limit_kmh_.publish(display_limit);
}

void PathTrackerNode::modeCallback(const std_msgs::Int32::ConstPtr& msg)
{
  const bool was_auto = this->mode_state_ == 3;
  const bool is_auto = msg->data == 3;
  this->mode_state_ = msg->data;
  mode_received_=std::chrono::steady_clock::now();
  force_gate_.mode(msg->data==3);
  temporary_stop_gate_.mode(msg->data==3);
  if (was_auto != is_auto)
  {
    this->speed_controller_.reset();
    this->have_control_time_ = false;
  }
}

double PathTrackerNode::computeStanelyControl(const double heading_error, const double cross_track_error, const double velocity)
{
  const double stanley_output = -1.0*(STANLEY_A*heading_error + std::atan2(STANLEY_K*cross_track_error, 1.5));
  // std::cout<<stanley_output<<"===="<< cross_track_error << "====="<<velocity<< "====="<<STANLEY_K<< "====="<<heading_error<<std::endl;

  return std::min(std::max(stanley_output, -M_PI/6.0), M_PI/6.0)/M_PI*180.0;
}

geometry_msgs::Twist PathTrackerNode::computeControlOutputs(const nav_msgs::Odometry& odom_robot, const geometry_msgs::Pose& pose_goal, double dt)
{
  // Heading Error
  tf2::Quaternion q_robot, q_goal;
  tf2::fromMsg(odom_robot.pose.pose.orientation, q_robot);
  tf2::fromMsg(pose_goal.orientation, q_goal);
  const tf2::Matrix3x3 m_robot = tf2::Matrix3x3(q_robot);
  const tf2::Matrix3x3 m_goal = tf2::Matrix3x3(q_goal);

  double roll, pitch, yaw_robot, yaw_goal;
  m_robot.getRPY(roll, pitch, yaw_robot);
  m_goal.getRPY(roll, pitch, yaw_goal);

  const double heading_error = unifyAngleRange(yaw_robot - yaw_goal);
  // std::cout<<yaw_robot<<"   "<<  yaw_goal<<std::endl;
  // Lateral Error
  // Signed horizontal distance to the goal tangent. Vehicle/map height must
  // never amplify steering error; this also handles coincident XY positions.
  const double dx=odom_robot.pose.pose.position.x-pose_goal.position.x;
  const double dy=odom_robot.pose.pose.position.y-pose_goal.position.y;
  const double lat_error=-dx*std::sin(yaw_goal)+dy*std::cos(yaw_goal);

  // Velocity
  tf2::Vector3 robot_vel;
  tf2::fromMsg(this->odom_world_robot_.twist.twist.linear, robot_vel);
  const double measured_velocity = robot_vel.length();
  const double arrival_age = this->have_speed_ ?
      std::chrono::duration<double>(std::chrono::steady_clock::now()-last_speed_receive_).count() : -1.0;
  const double header_age = this->have_speed_ ? (ros::Time::now()-speed_stamp_).toSec() : -1.0;
  const bool feedback_valid = this->have_speed_ && std::isfinite(measured_velocity) &&
      arrival_age >= 0.0 && arrival_age <= FEEDBACK_TIMEOUT &&
      header_age >= -0.1 && header_age <= FEEDBACK_TIMEOUT;
  const double velocity = std::isfinite(measured_velocity) ? measured_velocity : 0.0;

  geometry_msgs::Twist cmd_vel;
  if (PARAMS_UPDATED)
  {
    this->speed_controller_.configure(SPEED_SETTINGS);
    PARAMS_UPDATED = false;
  }
  const bool curve_speed_reduced=!force_active_ && target_speed_>0.0 &&
      target_speed_<std::min(MAX_SPEED,control_speed_limit_)-1e-3;
  cmd_vel.linear.x = this->speed_controller_.update(this->target_speed_, velocity,
      this->control_speed_limit_, dt, speed_stamp_.toSec(), this->mode_state_ == 3,
      feedback_valid, curve_speed_reduced);
  this->publishPIDDebug(velocity, cmd_vel.linear.x);

  // std::cout << "heading error: " << heading_error << "lat_error: " << lat_error << "velocity: " << velocity << std::endl;
  if (control_pose_valid_ && steering_goal_valid_)
    last_steering_command_=computeStanelyControl(heading_error,lat_error,velocity);
  // A missing/stale TF requests braking above and holds the previous steering;
  // do not calculate a new steering command from an old pose.
  cmd_vel.angular.z=last_steering_command_;
  return cmd_vel;
}

double PathTrackerNode::secondsNow() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void PathTrackerNode::joyCallback(const sensor_msgs::Joy::ConstPtr& msg) {
  const auto button=[&](int index) { return index>=0 && index<static_cast<int>(msg->buttons.size()) && msg->buttons[index]!=0; };
  bool malformed=force_button_>=static_cast<int>(msg->buttons.size()) ||
      cancel_button_>=static_cast<int>(msg->buttons.size()) ||
      temporary_stop_button_>=static_cast<int>(msg->buttons.size());
  bool brake=button(cancel_button_) || button(brake_button_) || button(temporary_stop_button_);
  if (brake_axis_>=0) {
    if (brake_axis_>=static_cast<int>(msg->axes.size()) || !std::isfinite(msg->axes[brake_axis_])) malformed=true;
    else brake=brake || msg->axes[brake_axis_]<0.8; // Xbox LT: +1 released, -1 pressed.
  }
  if (brake_button_>=static_cast<int>(msg->buttons.size())) malformed=true;
  const double age=msg->header.stamp.isZero()?0:(ros::Time::now()-msg->header.stamp).toSec();
  malformed=malformed || age < -0.1 || age>force_joy_timeout_;
  temporary_stop_gate_.joy(button(temporary_stop_button_),!malformed);
  force_gate_.joy(button(force_button_),brake || malformed,secondsNow(),force_joy_timeout_);
}

void PathTrackerNode::collisionStatusCallback(const karcher_local_planner::CollisionStatus::ConstPtr& msg) {
  collision_status_=*msg; collision_received_=std::chrono::steady_clock::now();
}
void PathTrackerNode::nonObstacleLimitCallback(const std_msgs::Float32::ConstPtr& msg) {
  non_obstacle_limit_=std::isfinite(msg->data) && msg->data>=0 ? msg->data : 0;
  non_obstacle_received_=std::chrono::steady_clock::now();
}
void PathTrackerNode::interactionCallback(const std_msgs::Int32::ConstPtr& msg) {
  interaction_state_=msg->data;
}
bool PathTrackerNode::safetyFresh() const {
  const auto now=std::chrono::steady_clock::now();
  const auto recent=[&](const std::chrono::steady_clock::time_point& time,double timeout) {
    return time!=std::chrono::steady_clock::time_point{} && std::chrono::duration<double>(now-time).count()<=timeout;
  };
  const double age=(ros::Time::now()-collision_status_.header.stamp).toSec();
  return recent(collision_received_,safety_timeout_) && !collision_status_.header.stamp.isZero() &&
      age>=-0.1 && age<=safety_timeout_ && collision_status_.healthy &&
      (collision_status_.state==0 || collision_status_.state==1 || collision_status_.state==3 || collision_status_.state==7) &&
      recent(mode_received_,1.0) && recent(limit_received_,safety_timeout_) &&
      recent(non_obstacle_received_,safety_timeout_) && interaction_state_>=0 && interaction_state_<=1;
}
bool PathTrackerNode::managerOperationalHold() const {
  if (PATH_SOURCE!=1 || !have_route_state_ || !route_state_.hold ||
      !route_state_.force_forward_allowed || route_state_.state>2 ||
      manager_generation_<=manager_switch_generation_) return false;
  const double age=(ros::Time::now()-route_state_.header.stamp).toSec();
  return !route_state_.header.stamp.isZero() && age>=-0.2 && age<=manager_path_timeout_ &&
      std::chrono::duration<double>(std::chrono::steady_clock::now()-manager_received_).count()<=manager_path_timeout_;
}

bool PathTrackerNode::globalSteering(geometry_msgs::Pose& goal,nav_msgs::Path& path) {
  global_steering_at_end_=false;
  if (!control_pose_valid_ || !original_path_valid_) return false;
  try {
    if (steering_global_revision_!=global_revision_) {
      steering_global_revision_=global_revision_; global_steering_progress_valid_=false;
    }
    const auto& pose=odom_world_robot_.pose.pose;
    const preview::Point position{pose.position.x,pose.position.y};
    const double heading=preview::yaw(pose.orientation);
    if (!global_steering_progress_valid_ && have_route_state_ && std::isfinite(route_state_.global_progress) &&
        route_state_.global_progress>=0 && route_state_.global_progress<=global_route_.s.back()) {
      const auto anchor=global_route_.project(position,std::max(0.0,route_state_.global_progress-5),
          route_state_.global_progress+30,heading,true);
      if (anchor.distance<=3.0) { global_steering_progress_=anchor.s; global_steering_progress_valid_=true; }
    }
    const auto current=global_route_.project(position,
        global_steering_progress_valid_?std::max(0.0,global_steering_progress_-5):0,
        global_steering_progress_valid_?global_steering_progress_+30:global_route_.s.back(),heading,true);
    if (!std::isfinite(current.distance) || current.distance>3.0) return false;
    global_steering_progress_=current.s; global_steering_progress_valid_=true;
    global_steering_at_end_=global_route_.s.back()-current.s<=manager_endpoint_distance_;
    const auto target=global_route_.at(std::min(global_route_.s.back(),current.s+manager_lookahead_distance_));
    goal.position.x=target.p.x; goal.position.y=target.p.y; goal.position.z=0;
    tf2::Quaternion q; q.setRPY(0,0,target.heading); goal.orientation=tf2::toMsg(q);
    const auto working=preview::routeSlice(global_route_,current.s,
        std::min(global_route_.s.back(),current.s+forward_window_distance_),0.2);
    path.header.frame_id=world_frame_; path.header.stamp=ros::Time::now(); path.poses.clear();
    for (std::size_t i=0;i<working.p.size();++i) {
      geometry_msgs::PoseStamped p; p.header=path.header;
      p.pose.position.x=working.p[i].x; p.pose.position.y=working.p[i].y;
      q.setRPY(0,0,working.at(working.s[i]).heading); p.pose.orientation=tf2::toMsg(q); path.poses.push_back(p);
    }
    return path.poses.size()>=2;
  } catch (const std::exception&) { return false; }
}

void PathTrackerNode::timerCallback(const ros::TimerEvent&)
{
  const bool was_force=force_active_;
  const bool was_temporary_stop=temporary_stop_active_;
  temporary_stop_active_=temporary_stop_gate_.requested();
  global_endpoint_braking_=false; global_remaining_distance_=-1.0;
  selected_path_valid_=updateControlPose(path_status_) && selectPath(path_status_);
  const bool operational_hold=managerOperationalHold();
  geometry_msgs::Pose global_goal; nav_msgs::Path global_window;
  const bool global_valid=globalSteering(global_goal,global_window);
  const bool requested=force_gate_.requested(secondsNow(),force_joy_timeout_);
  // A commitment is authoritative only in manager execution mode. Never drive
  // an arbitrary cached/preview path, or fall back to global on a bad commitment.
  const bool force_committed=PATH_SOURCE==1 && have_route_state_ && route_state_.state==2;
  bool force_route_valid=false;
  nav_msgs::Path force_window;
  geometry_msgs::Pose force_goal;
  if (force_committed) {
    force_route_valid=selected_path_valid_;
    // Validate obstacle-held geometry even before A is pressed. This keeps a
    // normal obstacle stop distinct from an invalid-route fault for steering.
    if (!force_route_valid && operational_hold) {
      std::string reason;
      force_route_valid=selectPath(reason,true);
      if (!force_route_valid) path_status_=reason;
    }
    if (force_route_valid) { force_window=local_path_; force_goal=pose_world_goal_; }
  } else {
    force_route_valid=global_valid;
    force_window=global_window; force_goal=global_goal;
  }
  // A waiting manager can hold before prepareRoute runs. Its global fallback
  // must still respect the original route's five-metre endpoint brake zone.
  const bool force_global_endpoint=!force_committed && global_valid &&
      global_route_.s.back()-global_steering_progress_<=global_endpoint_brake_distance_;
  // Fault holds, route endpoints and invalid global geometry cannot be bypassed.
  force_active_=!temporary_stop_active_ && requested && safetyFresh() && global_valid && force_route_valid && !global_steering_at_end_ &&
      !global_endpoint_braking_ && !force_global_endpoint &&
      non_obstacle_limit_>0 && speed_controller_.tableValid() &&
      !manager_at_end_ && (selected_path_valid_ || operational_hold);
  const double feedback_age=have_speed_ ? std::chrono::duration<double>(std::chrono::steady_clock::now()-last_speed_receive_).count() : -1;
  const double header_age=have_speed_ ? (ros::Time::now()-speed_stamp_).toSec() : -1;
  force_active_=force_active_ && feedback_age>=0 && feedback_age<=FEEDBACK_TIMEOUT && header_age>=-0.1 && header_age<=FEEDBACK_TIMEOUT;
  // A fault during an override requires another deliberate release/press. This
  // also prevents alternating normal/force routes from repeatedly rearming it.
  if (was_force && !force_active_ && requested) force_gate_.cancel();
  if (was_force!=force_active_ || was_temporary_stop!=temporary_stop_active_) {
    speed_controller_.reset(); have_control_time_=false;
  }
  steering_goal_valid_=selected_path_valid_;
  nav_msgs::Path steering_path=local_path_;
  const bool stopped_reference=!selected_path_valid_ || speed_limit_<=0 ||
      (collision_status_.healthy && collision_status_.obstacle_stop);
  if (force_active_) {
    steering_goal_valid_=force_route_valid;
    pose_world_goal_=force_goal; steering_path=force_window;
  } else if (force_committed && !force_route_valid) {
    // Invalid commitment: brake and retain the last steering command, including
    // after the override gate cancels. Never steer toward a different route
    // solely because the committed geometry/decision became unavailable.
    steering_goal_valid_=false; steering_path.poses.clear();
  } else if (stopped_reference) {
    steering_goal_valid_=global_valid;
    if (global_valid) { pose_world_goal_=global_goal; steering_path=global_window; }
  }
  // Collision prediction and steering must see the exact same override route.
  // Without an override, retain the existing global reference for a held route.
  if (force_active_) {
    local_path_=force_window;
  } else if (!selected_path_valid_ && operational_hold) {
    if (global_valid) local_path_=global_window;
    else local_path_.poses.clear();
  } else if (!selected_path_valid_) local_path_.poses.clear();
  local_path_.header.frame_id=world_frame_; local_path_.header.stamp=ros::Time::now();
  if (!steering_goal_valid_) steering_path.poses.clear();
  pub_active_path_.publish(local_path_); pub_steering_path_.publish(steering_path);
  std_msgs::Int32 source; source.data=PATH_SOURCE; pub_path_source_.publish(source);
  const std::string force_route_name=force_committed ? "committed /path_plan" : "original global route";
  std_msgs::String status;
  status.data=path_status_+(force_active_ ? "; force-forward follows "+force_route_name :
      (stopped_reference && global_valid && steering_goal_valid_ ? "; steering follows original global route" : ""));
  if (temporary_stop_active_) status.data+="; joystick B temporary stop";
  pub_path_status_.publish(status);
  const auto now=std::chrono::steady_clock::now();
  elapsed_dt_=have_control_time_ ? std::chrono::duration<double>(now-last_control_time_).count() : 0;
  timing_reset_=!have_control_time_ || !std::isfinite(elapsed_dt_) || elapsed_dt_<=0 || elapsed_dt_>PID_MAX_DT;
  last_control_time_=now; have_control_time_=true;
  if (timing_reset_) speed_controller_.reset();
  const double integration_dt=timing_reset_?0:elapsed_dt_;
  const bool limit_fresh=limit_received_!=std::chrono::steady_clock::time_point{} &&
      std::chrono::duration<double>(now-limit_received_).count()<=safety_timeout_;
  control_speed_limit_=force_active_ ? std::min({force_speed_,non_obstacle_limit_,MAX_SPEED}) : (limit_fresh?speed_limit_:0);
  if (temporary_stop_active_) control_speed_limit_=0.0;
  const double effective_max=std::min(MAX_SPEED,control_speed_limit_);
  const double planned_speed=computeTargetSpeedFromPath(local_path_,effective_max,std::min(MIN_SPEED,effective_max),K_GAIN,false);
  // A zero global-end target enters the existing negative brake-PID branch
  // while moving; positive-target reductions elsewhere still behave as before.
  target_speed_=temporary_stop_active_ ? 0.0 : force_active_ ? effective_max :
      (!selected_path_valid_ || !steering_goal_valid_ ? -1.0 :
       global_endpoint_braking_ ? 0.0 :
       manager_at_end_ ? -1.0 : std::min(planned_speed,effective_max));
  std_msgs::Float32 target,current,display;
  target.data=std::round(target_speed_*10)/10; current.data=std::round(current_speed_*10)/10;
  display.data=std::max(0.0,target_speed_)*3.6;
  pub_target_speed_.publish(target); pub_current_speed_.publish(current); pub_target_speed_kmh_.publish(display);
  const auto command=computeControlOutputs(odom_world_robot_,pose_world_goal_,integration_dt);
  pub_cmd_vel_.publish(command); // Existing diagnostic/compatibility topic.
  karcher_local_planner::TrackerCommand drive;
  drive.header.stamp=ros::Time::now(); drive.command=command;
  drive.force_forward=force_active_;
  drive.inputs_valid=control_pose_valid_ && steering_goal_valid_ &&
      (selected_path_valid_ || (force_active_ && force_route_valid && operational_hold));
  pub_drive_command_.publish(drive);
  // Tell the SINGLE /speed_limit publisher the already-authorized cap.
  // Do not publish /speed_limit here or derive authorization from that echo.
  std_msgs::Float32 force_limit;
  force_limit.data=drive.force_forward && drive.inputs_valid ? control_speed_limit_ : 0.0;
  pub_force_limit_.publish(force_limit);
  std_msgs::Bool active; active.data=force_active_; pub_force_active_.publish(active);
  status.data=force_active_?"ACTIVE: hold A, following "+force_route_name+", target "+std::to_string(effective_max)+" m/s":
      (requested?"BLOCKED: check localization, global route, collision health, interaction, mode, feedback and manager permission":
                 "inactive: release then hold A in autonomous mode; joystick timeout 0.3 s");
  pub_force_status_.publish(status);
  active.data=temporary_stop_active_; pub_temporary_stop_active_.publish(active);
  status.data=temporary_stop_active_ ?
      "ACTIVE: hold B, zero autonomous speed target; valid release resumes normal control" :
      "inactive: hold B in autonomous mode for a temporary stop";
  pub_temporary_stop_status_.publish(status);
}

void PathTrackerNode::publishPIDDebug(double velocity, double command)
{
  const control::SpeedDebug& speed = this->speed_controller_.debug();
  const control::PIDDebug& pid = speed.pid;
  diagnostic_msgs::DiagnosticArray message;
  message.header.stamp = ros::Time::now();
  diagnostic_msgs::DiagnosticStatus status;
  status.name = "path_tracker/speed_pid";
  status.hardware_id = "vehicle_speed_controller";
  status.level = this->mode_state_ == 3 && (!speed.active || this->timing_reset_) ?
      diagnostic_msgs::DiagnosticStatus::WARN : diagnostic_msgs::DiagnosticStatus::OK;
  status.message = global_endpoint_braking_ && selected_path_valid_ && speed.active ?
      "Global route end: active braking" : speed.reason;
  const auto add = [&status](const std::string& key, const std::string& value)
  {
    diagnostic_msgs::KeyValue entry;
    entry.key = key;
    entry.value = value;
    status.values.push_back(entry);
  };
  const auto number = [&add](const std::string& key, double value)
  {
    add(key, std::to_string(value));
  };
  const auto flag = [&add](const std::string& key, bool value)
  {
    add(key, value ? "true" : "false");
  };
  add("speed_source", "/odom.twist.twist.linear magnitude (m/s)");
  number("path_source", PATH_SOURCE);
  add("path_status", path_status_);
  flag("selected_path_valid", selected_path_valid_);
  flag("global_endpoint_braking", global_endpoint_braking_);
  number("global_remaining_distance_m", global_remaining_distance_);
  number("global_endpoint_brake_distance_m", global_endpoint_brake_distance_);
  number("feedback_speed_mps", velocity);
  number("feedback_forward_speed_mps", this->current_speed_);
  number("target_speed_mps", this->target_speed_);
  number("speed_limit_mps", this->speed_limit_);
  number("effective_control_limit_mps",control_speed_limit_);
  flag("force_forward_active",force_active_);
  flag("temporary_stop_active",temporary_stop_active_);
  flag("steering_goal_valid",steering_goal_valid_);
  number("error_mps", pid.error);
  number("p_term", pid.p);
  number("i_term", pid.i);
  number("d_term", pid.d);
  number("elapsed_dt_seconds", this->elapsed_dt_);
  number("pid_dt_seconds", pid.dt);
  number("integration_dt_seconds", pid.integration_enabled ? pid.dt : 0.0);
  number("unclamped_pid_output", pid.unclamped_output);
  number("pid_output", pid.output);
  number("applied_pid_output", speed.braking ? 0.0 : command-speed.base);
  add("pid_units", "throttle percentage points; legacy brake terms logged separately");
  number("reference_speed_mps", speed.reference);
  number("effective_target_speed_mps", speed.effective_target);
  number("base_throttle_percent", speed.base);
  number("pid_correction_percent", speed.correction);
  number("raw_command_percent", speed.raw_command);
  number("limited_command_percent", speed.command);
  number("turn_brake_final_percent",speed.turn_brake_final_percent);
  number("calibrated_max_speed_mps", this->speed_controller_.maximumSpeed());
  number("feedback_arrival_age_seconds", this->have_speed_ ?
      std::chrono::duration<double>(std::chrono::steady_clock::now()-last_speed_receive_).count() : -1.0);
  number("feedback_header_age_seconds", this->have_speed_ ? (ros::Time::now()-speed_stamp_).toSec() : -1.0);
  number("brake_p_term_normalized", speed.brake_pid.p);
  number("brake_i_term_normalized", speed.brake_pid.i);
  number("brake_d_term_normalized", speed.brake_pid.d);
  number("tracker_command_percent", command);
  number("integral_output_limit", SPEED_SETTINGS.integral_limit);
  number("effective_pid_output_limit", SPEED_SETTINGS.correction_limit);
  number("mode_state", this->mode_state_);
  flag("controller_active", speed.active);
  flag("feedback_valid", this->have_speed_ &&
      std::chrono::duration<double>(std::chrono::steady_clock::now()-last_speed_receive_).count() <= FEEDBACK_TIMEOUT &&
      (ros::Time::now()-speed_stamp_).toSec() >= -0.1 && (ros::Time::now()-speed_stamp_).toSec() <= FEEDBACK_TIMEOUT);
  flag("timing_reset", this->timing_reset_);
  flag("output_saturated", pid.saturated);
  flag("integral_limited", pid.integral_limited);
  flag("integration_enabled", pid.integration_enabled);
  flag("integration_blocked_by_saturation", pid.integration_blocked);
  flag("overspeed_active", speed.overspeed);
  flag("stop_active", speed.stop);
  flag("braking_active", speed.braking);
  flag("turn_braking_active",speed.turn_braking);
  flag("throttle_slew_limited", speed.slew_limited);
  flag("map_coverage_capped", speed.map_capped);
  flag("startup_command_fade", speed.startup_fade);
  message.status.push_back(status);
  this->pub_pid_debug_.publish(message);
}

} // namespace path_tracker

int main(int argc, char** argv)
{
  ros::init(argc, argv, "path_tracker_node");
  path_tracker::PathTrackerNode path_tracker_node;
  ros::NodeHandle nh;
  ros::spin();  // spin the ros node.
  return 0;
}

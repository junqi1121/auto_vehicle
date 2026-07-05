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


namespace path_tracker
{

// Dynamic Parameters
bool PARAMS_UPDATED;
int LOOK_AHEAD_WP_NUM;
double PID_Kp, PID_Ki, PID_Kd;
double ACCEL_MAX, TANH_GAIN;
double STANLEY_A, STANLEY_K;

// Curvature
double K_GAIN;
double MAX_SPEED;
double MIN_SPEED;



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
                                  double gain)
{
  // If we are reaching end point, slow down to zero
  if (local_path.poses.size() <= 20) {
    return -1.0;
  }

  double max_k = 0.0;
  for(int i = 0; i < local_path.poses.size()-2; i++)
  {
    // 这里示例用路径的前三个点估计当前局部曲率
    const auto& p1 = local_path.poses[i];
    const auto& p2 = local_path.poses[i+1];
    const auto& p3 = local_path.poses[i+2];

    double kappa = computeCurvature3pt(p1, p2, p3);  // 曲率 >= 0
    if (std::fabs(kappa) > max_k)
    {
      max_k = kappa;
    }
  }
  
  // 简单映射：曲率越大 -> 速度越低
  // 例如 v = max_speed / (1 + gain * κ)
  double v = max_speed / (1.0 + gain * std::fabs(max_k));

  // 速度限幅
  v = std::min(v, max_speed);
  v = std::max(v, min_speed);

  return v;
}

void dynamicParamCallback(const path_tracker::path_trackerConfig& config, uint32_t level)
{
  // PID
  PID_Kp = config.PID_Kp;
  PID_Ki = config.PID_Ki;
  PID_Kd = config.PID_Kd;

  // TANH
  ACCEL_MAX = config.accel_max;
  TANH_GAIN = config.tanh_gain;

  // Stanley
  STANLEY_A = config.stanley_A;
  STANLEY_K = config.stanley_K;

  // Curvature
  K_GAIN = config.k_gain;
  MAX_SPEED = config.max_speed;
  MIN_SPEED = config.min_speed;
  
  LOOK_AHEAD_WP_NUM = config.look_ahead_wp_num;
  PARAMS_UPDATED = true;
}

PathTrackerNode::PathTrackerNode() : tf2_listener_(tf2_buffer_)
{
  f = boost::bind(&dynamicParamCallback, _1, _2);
  server.setCallback(f);

  this->sub_robot_odom_ = nh_.subscribe("/odom", 1, &PathTrackerNode::robotOdomCallback, this);
  this->sub_robot_speed_ = nh_.subscribe("/vehicle_speed_kmh", 1, &PathTrackerNode::speedCallback, this);
  this->sub_local_path_ = nh_.subscribe("/path_tracker/planning/local_path", 1, &PathTrackerNode::localPathCallback, this);
  this->pub_cmd_vel_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_tracker", 1);
  this->pub_current_speed_ = nh_.advertise<std_msgs::Float32>("/path_tracker/current_speed", 1);
  this->pub_target_speed_ = nh_.advertise<std_msgs::Float32>("/path_tracker/target_speed", 1);

  // Initialization
  this->robot_frame_ = "front_link";
  this->world_frame_ = "map";

  this->pid_ = control::PID(0.1, ACCEL_MAX, -ACCEL_MAX, PID_Kp, PID_Ki, PID_Kd);
  this->loop_rate_hz_ = 20.0;

  double period = 1.0 / std::max(1.0, loop_rate_hz_);
  timer_ = nh_.createTimer(ros::Duration(period),
                            &PathTrackerNode::timerCallback, this);
}

void PathTrackerNode::localPathCallback(const nav_msgs::Path::ConstPtr& path)
{
  // Calculate absolute errors (wrt to world frame)
  this->local_path_ = *path.get();
  this->pose_world_goal_ = path->poses[10 + LOOK_AHEAD_WP_NUM].pose;

  // // Dynamically adjust the target speed based on the curvature
  // this->target_speed_ = computeTargetSpeedFromPath(this->local_path_, MAX_SPEED, MIN_SPEED, K_GAIN);
  // std_msgs::Float32 target_speed_msg, current_speed_msg;
  // target_speed_msg.data = std::round(this->target_speed_*10.0)/10.0;
  // current_speed_msg.data = std::round(this->current_speed_*10.0)/10.0;
  // this->pub_target_speed_.publish(target_speed_msg);
  // this->pub_current_speed_.publish(current_speed_msg);
  // this->pub_cmd_vel_.publish(computeControlOutputs(this->odom_world_robot_, this->pose_world_goal_));

  return;
}

void PathTrackerNode::robotOdomCallback(const nav_msgs::Odometry::ConstPtr& odom)
{
  // Get the robot pose in "map" frame from TF
  try{
    geometry_msgs::TransformStamped tf_msg;
    nav_msgs::Odometry odom_robot;
    tf_msg = tf2_buffer_.lookupTransform(this->world_frame_, this->robot_frame_, ros::Time(0), ros::Duration(1.0));
    odom_robot.header.stamp = tf_msg.header.stamp;
    odom_robot.header.frame_id = this->world_frame_;
    odom_robot.child_frame_id = this->robot_frame_;
    
    odom_robot.pose.pose.position.x = tf_msg.transform.translation.x;
    odom_robot.pose.pose.position.y = tf_msg.transform.translation.y;
    odom_robot.pose.pose.position.z = tf_msg.transform.translation.z;

    odom_robot.pose.pose.orientation = tf_msg.transform.rotation;
    this->odom_world_robot_ = odom_robot;
    // ROS_INFO_THROTTLE(1.0, "PathTracker: map -> front_link get");
  }
  catch(tf2::TransformException &ex){
    ROS_WARN_THROTTLE(1.0, "TF NOT AVAILABLE, DONGEN PLS CHECK");
  }

  // Stitch the velocity info from odom data
  this->odom_world_robot_.twist = odom->twist;
  this->current_speed_ = odom->twist.twist.linear.x;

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

double PathTrackerNode::computeStanelyControl(const double heading_error, const double cross_track_error, const double velocity)
{
  const double stanley_output = -1.0*(STANLEY_A*heading_error + std::atan2(STANLEY_K*cross_track_error, 1.5));
  // std::cout<<stanley_output<<"===="<< cross_track_error << "====="<<velocity<< "====="<<STANLEY_K<< "====="<<heading_error<<std::endl;

  return std::min(std::max(stanley_output, -M_PI/6.0), M_PI/6.0)/M_PI*180.0;
}

geometry_msgs::Twist PathTrackerNode::computeControlOutputs(const nav_msgs::Odometry& odom_robot, const geometry_msgs::Pose& pose_goal)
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
  tf2::Vector3 point_robot, point_goal;
  tf2::fromMsg(odom_robot.pose.pose.position, point_robot);
  tf2::fromMsg(pose_goal.position, point_goal);
  const tf2::Vector3 V_goal_robot = point_robot - point_goal;
  const double angle_goal_robot = std::atan2(V_goal_robot.getY(), V_goal_robot.getX());
  const double angle_diff = angle_goal_robot - yaw_goal;
  const double lat_error = V_goal_robot.length()*std::sin(angle_diff);

  // Velocity
  tf2::Vector3 robot_vel;
  tf2::fromMsg(this->odom_world_robot_.twist.twist.linear, robot_vel);
  const double velocity = robot_vel.length();

  geometry_msgs::Twist cmd_vel;
  if (PARAMS_UPDATED)
  {
    this->pid_.updateSettings(PID_Kp, PID_Ki, PID_Kd);
    PARAMS_UPDATED = false;
  }
  cmd_vel.linear.x = this->pid_.calculate(this->target_speed_, velocity);

  // const double a = std::clamp(cmd.linear.x/100.0, -a_max, a_max);
  const double a = std::min(std::max(cmd_vel.linear.x, -ACCEL_MAX), ACCEL_MAX);
  const double throttle = tanh(TANH_GAIN*a)/tanh(TANH_GAIN);
  cmd_vel.linear.x = throttle*100.0;

  // std::cout << "heading error: " << heading_error << "lat_error: " << lat_error << "velocity: " << velocity << std::endl;
  cmd_vel.angular.z = computeStanelyControl(heading_error, lat_error, velocity);
  return cmd_vel;
}

void PathTrackerNode::timerCallback(const ros::TimerEvent&)
{
  // Dynamically adjust the target speed based on the curvature
  this->target_speed_ = computeTargetSpeedFromPath(this->local_path_, MAX_SPEED, MIN_SPEED, K_GAIN);
  std_msgs::Float32 target_speed_msg, current_speed_msg;
  target_speed_msg.data = std::round(this->target_speed_*10.0)/10.0;
  current_speed_msg.data = std::round(this->current_speed_*10.0)/10.0;
  this->pub_target_speed_.publish(target_speed_msg);
  this->pub_current_speed_.publish(current_speed_msg);
  this->pub_cmd_vel_.publish(computeControlOutputs(this->odom_world_robot_, this->pose_world_goal_));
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



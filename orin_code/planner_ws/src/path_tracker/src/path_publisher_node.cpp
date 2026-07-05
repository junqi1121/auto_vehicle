/** path_publisher_node.cpp
 *
 * MIT License
 * ROS Node for publishing short term paths (load from txt)
 */

#include <fstream>
#include <sstream>
#include <limits>
#include <cfloat>

#include "path_tracker/math_utils.hpp"
#include "path_tracker/path_publisher_node.hpp"

namespace path_tracker
{

// Dynamic Parameters
double SPEED_TARGET;
double LOCAL_PREV_WP_NUM;
double LOCAL_NEXT_WP_NUM;
bool   PARAMS_UPDATED = false;

static std::string g_path_txt;  // 新增：轨迹txt路径

void dynamicParamCallback(const path_tracker::path_publisherConfig& config, uint32_t)
{
  // 保留已有动态参数（窗口大小、目标速度仍然有用）
  SPEED_TARGET      = config.speed_target;
  LOCAL_PREV_WP_NUM = config.local_prev_wp_num;
  LOCAL_NEXT_WP_NUM = config.local_next_wp_num;
  PARAMS_UPDATED = true; // 仅用于刷新局部窗口 & 误差目标，轨迹不再按AB生成
}

PathPublisherNode::PathPublisherNode() : tf2_listener_(tf2_buffer_)
{
  f = boost::bind(&dynamicParamCallback, _1, _2);
  server.setCallback(f);

  this->timer_ = nh_.createTimer(ros::Duration(0.5), &PathPublisherNode::timerCallback, this);

  // 话题名称不变
  this->pub_global_path_        = nh_.advertise<nav_msgs::Path>("/path_tracker/planning/global_path", 1);
  this->pub_local_path_         = nh_.advertise<nav_msgs::Path>("/path_tracker/planning/local_path", 1);
  this->pub_abs_position_error_ = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/abs_position_error", 1);
  this->pub_abs_heading_error_  = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/abs_heading_error", 1);
  this->pub_abs_speed_error_    = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/abs_speed_error", 1);
  this->pub_rms_position_error_ = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/rms_position_error", 1);
  this->pub_rms_heading_error_  = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/rms_heading_error", 1);
  this->pub_rms_speed_error_    = nh_.advertise<std_msgs::Float32>("/path_tracker/planning/rms_speed_error", 1);

  // Initialization
  this->robot_frame_ = "front_link";
  this->world_frame_ = "map";

  this->global_path_msg_.header.frame_id = this->world_frame_;
  this->local_path_msg_.header.frame_id  = this->world_frame_;

  // 从参数读取txt路径（默认给出一个路径，也可在launch里传入）
  // nh_.param<std::string>("path_txt", g_path_txt, std::string("/home/paper/planner_ws/src/path_tracker/trajectory/trajectory6Dpose.txt"));
  nh_.param<std::string>("path_txt", g_path_txt, std::string("/home/paper/planner_ws/src/path_tracker/trajectory/new_smooth.txt"));
  this->global_path_msg_.poses = loadPathFromTxt(g_path_txt);

  this->abs_position_error_.data = 0.0;
  this->abs_heading_error_.data  = 0.0;
  this->abs_speed_error_.data    = 0.0;
  this->rms_position_error_.data = 0.0;
  this->rms_heading_error_.data  = 0.0;
  this->rms_speed_error_.data    = 0.0;

  this->current_id_ = 0;
  this->num_time_steps_ = 1;
  this->sum_sqr_position_error_ = 0.0;
  this->sum_sqr_heading_error_  = 0.0;
  this->sum_sqr_speed_error_    = 0.0;
}

void PathPublisherNode::timerCallback(const ros::TimerEvent &)
{
  // 轨迹已由txt装载；动态参数更新只影响局部窗口与误差目标
  if (PARAMS_UPDATED) {
    PARAMS_UPDATED = false;
  }
  
  try{
    geometry_msgs::TransformStamped tf_msg;
    nav_msgs::Odometry odom;
    tf_msg = tf2_buffer_.lookupTransform(this->world_frame_, this->robot_frame_, ros::Time(0), ros::Duration(1.0));
    odom.header.stamp = tf_msg.header.stamp;
    odom.header.frame_id = this->world_frame_;
    odom.child_frame_id = this->robot_frame_;
    
    odom.pose.pose.position.x = tf_msg.transform.translation.x;
    odom.pose.pose.position.y = tf_msg.transform.translation.y;
    odom.pose.pose.position.z = tf_msg.transform.translation.z;

    odom.pose.pose.orientation = tf_msg.transform.rotation;
    odom_world_robot_ = odom;
    // ROS_INFO_THROTTLE(1.0, "map -> front_link get");
  }
  catch(tf2::TransformException &ex){
    ROS_WARN_THROTTLE(1.0, "TF NOT AVAILABLE, DONGEN PLS CHECK");
  }

  publishGlobalPath();
  publishLocalPath(this->odom_world_robot_.pose.pose, (int)LOCAL_PREV_WP_NUM, (int)LOCAL_NEXT_WP_NUM);

  // 误差计算
  const std::pair<double, double> abs_errors =
      calculatePoseError(this->odom_world_robot_.pose.pose, this->pose_world_goal_);
  this->abs_position_error_.data = abs_errors.first;
  this->abs_heading_error_.data  = abs_errors.second;

  tf2::Vector3 velocity;
  tf2::fromMsg(this->odom_world_robot_.twist.twist.linear, velocity);
  this->abs_speed_error_.data = velocity.length() - SPEED_TARGET;

  // RMS
  this->sum_sqr_position_error_ += std::pow(abs_errors.first, 2);
  this->sum_sqr_heading_error_  += std::pow(abs_errors.second, 2);
  this->sum_sqr_speed_error_    += std::pow(this->abs_speed_error_.data, 2);
  this->rms_position_error_.data = std::sqrt(sum_sqr_position_error_/num_time_steps_);
  this->rms_heading_error_.data  = std::sqrt(sum_sqr_heading_error_/num_time_steps_);
  this->rms_speed_error_.data    = std::sqrt(sum_sqr_speed_error_/num_time_steps_);

  // 发布误差
  this->pub_abs_position_error_.publish(this->abs_position_error_);
  this->pub_abs_heading_error_.publish(this->abs_heading_error_);
  this->pub_abs_speed_error_.publish(this->abs_speed_error_);
  this->pub_rms_position_error_.publish(this->rms_position_error_);
  this->pub_rms_heading_error_.publish(this->rms_heading_error_);
  this->pub_rms_speed_error_.publish(this->rms_speed_error_);

  this->num_time_steps_++;
}

void PathPublisherNode::robotOdomCallback(const nav_msgs::Odometry::ConstPtr &odom)
{
  this->world_frame_ = "map";
  this->robot_frame_ = "front_link";
  this->odom_world_robot_ = *odom.get();

}

/* ---------------- 新增：从txt读取全局路径 ---------------- */
std::vector<geometry_msgs::PoseStamped>
PathPublisherNode::loadPathFromTxt(const std::string& filepath)
{
  std::vector<geometry_msgs::PoseStamped> poses;
  std::ifstream fin(filepath.c_str());
  if (!fin.is_open()) {
    ROS_ERROR_STREAM("Failed to open path txt: " << filepath);
    return poses;
  }

  std::string line;
  while (std::getline(fin, line)) {
    if (line.empty()) continue;
    std::istringstream iss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (!(iss >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      // 兼容可能只有 x y 的情况（无姿态）
      iss.clear();
      iss.str(line);
      if (iss >> x >> y) {
        geometry_msgs::PoseStamped p;
        p.pose.position.x = x;
        p.pose.position.y = y;
        p.pose.position.z = 0.0;
        tf2::Quaternion q; q.setRPY(0,0,0);
        p.pose.orientation = tf2::toMsg(q);
        poses.push_back(p);
      }
      continue;
    }
    geometry_msgs::PoseStamped p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.position.z = z;
    p.pose.orientation.x = qx;
    p.pose.orientation.y = qy;
    p.pose.orientation.z = qz;
    p.pose.orientation.w = qw;
    poses.push_back(p);
  }
  fin.close();

  if (poses.size() < 2) {
    ROS_WARN("Loaded path has <2 poses; orientations may be invalid.");
  }

  // 设定 frame_id（消息头会在发布时统一赋值）
  for (auto& p : poses) p.header.frame_id = this->world_frame_;

  // 若存在最后一个姿态四元数无效的情况，可做一次归一化
  for (auto& p : poses) {
    tf2::Quaternion q;
    tf2::fromMsg(p.pose.orientation, q);
    if (q.length2() > 0) { q.normalize(); p.pose.orientation = tf2::toMsg(q); }
  }

  ROS_INFO_STREAM("Loaded " << poses.size() << " poses from " << filepath);
  return poses;
}
/* ------------------------------------------------------ */

void PathPublisherNode::publishGlobalPath()
{
  this->global_path_msg_.header.stamp = ros::Time::now();
  this->global_path_msg_.header.frame_id = this->world_frame_;
  this->pub_global_path_.publish(this->global_path_msg_);
}

void PathPublisherNode::publishLocalPath(const geometry_msgs::Pose &robot_pose, const int n_wp_prev, const int n_wp_post)
{
  if (this->global_path_msg_.poses.empty()) { 
    ROS_WARN_THROTTLE(2.0, "Global Path is empty.");
    return;
  }

  int id_next = nextWaypoint(robot_pose, this->global_path_msg_, this->current_id_);

  if (id_next >= (int)this->global_path_msg_.poses.size() - 1) {
    ROS_WARN_THROTTLE(2.0, "Robot has reached the end of the track, please restart.");
    id_next = (int)this->global_path_msg_.poses.size() - 1;
  }

  this->current_id_ = std::max(this->current_id_, id_next - 1);
  const int id_start = std::max(id_next - n_wp_prev, 0);
  const int id_end   = std::min(id_next + n_wp_post, (int)this->global_path_msg_.poses.size() - 1);

  auto start = this->global_path_msg_.poses.begin() + id_start;
  auto end   = this->global_path_msg_.poses.begin() + id_end + 1; // 包含 id_end
  this->local_path_msg_.header.stamp = ros::Time::now();
  this->local_path_msg_.header.frame_id = this->world_frame_;
  this->local_path_msg_.poses.assign(start, end);
  this->pub_local_path_.publish(this->local_path_msg_);

  if ((int)this->local_path_msg_.poses.size() > n_wp_prev) {
    this->pose_world_goal_ = this->local_path_msg_.poses[n_wp_prev].pose;
  } else {
    this->pose_world_goal_ = this->local_path_msg_.poses.back().pose;
  }
}

int PathPublisherNode::closestWaypoint(const geometry_msgs::Pose &robot_pose, const nav_msgs::Path &path, const int id_start)
{
  double min_dist = DBL_MAX;
  int id_closest = id_start;
  for (int i = id_start; i < (int)path.poses.size()-1; ++i)
  {
    // Heading Error
    const double yaw_wp = atan2(path.poses[i+1].pose.position.y - path.poses[i].pose.position.y, 
                                path.poses[i+1].pose.position.x - path.poses[i].pose.position.x);
      
    tf2::Quaternion q_robot;
    tf2::fromMsg(robot_pose.orientation, q_robot);
    const tf2::Matrix3x3 m_robot = tf2::Matrix3x3(q_robot);
    double roll, pitch, yaw_robot;
    m_robot.getRPY(roll, pitch, yaw_robot);

    const double heading_error = unifyAngleRange(yaw_robot - yaw_wp);
    if (fabs(heading_error) >= M_PI/2.0)
    {
      continue;
    }

    const double dist = std::hypot(robot_pose.position.x - path.poses[i].pose.position.x,
                                   robot_pose.position.y - path.poses[i].pose.position.y);
    if (dist <= min_dist) {
      min_dist = dist;
      id_closest = i;
    }
  }
  
  return id_closest;
}

int PathPublisherNode::nextWaypoint(const geometry_msgs::Pose &robot_pose, const nav_msgs::Path &path, const int id_start)
{
  const int id_closest = closestWaypoint(robot_pose, path, id_start);
  double yaw_T_robot_wp = atan2((path.poses[id_closest].pose.position.y - robot_pose.position.y),
                                (path.poses[id_closest].pose.position.x - robot_pose.position.x));

  const double yaw_robot = getYawFromOrientation(robot_pose.orientation);
  const double angle = std::fabs(yaw_robot - yaw_T_robot_wp);
  const double angle_norm = std::min(2 * M_PI - angle, angle);

  int id_next = id_closest;
  if (angle_norm > M_PI / 2.0 && id_closest + 1 < (int)path.poses.size()) {
    id_next = id_closest + 1;
  }

  // std::cout << robot_pose.position.x << " " << robot_pose.position.y << " | " << path.poses[id_next].pose.position.x << " " << path.poses[id_next].pose.position.y << std::endl;

  return id_next;
}

double PathPublisherNode::getYawFromOrientation(const geometry_msgs::Quaternion &orientation)
{
  tf2::Quaternion q;
  tf2::fromMsg(orientation, q);
  const tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  return yaw;
}

tf2::Transform PathPublisherNode::convertPoseToTransform(const geometry_msgs::Pose &pose)
{
  tf2::Transform T;
  T.setOrigin(tf2::Vector3(pose.position.x, pose.position.y, 0));
  tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  if (q.length2() > 0) q.normalize();
  T.setRotation(q);
  return T;
}

std::pair<double, double> PathPublisherNode::calculatePoseError(const geometry_msgs::Pose &pose_robot,
                                                                const geometry_msgs::Pose &pose_goal)
{
  const double position_error = std::hypot(
      pose_robot.position.x - pose_goal.position.x,
      pose_robot.position.y - pose_goal.position.y);

  tf2::Quaternion q_robot, q_wp;
  tf2::fromMsg(pose_robot.orientation, q_robot);
  tf2::fromMsg(pose_goal.orientation,  q_wp);
  const tf2::Matrix3x3 m_robot(q_robot), m_goal(q_wp);

  double r, p, yaw_robot, yaw_wp;
  m_robot.getRPY(r, p, yaw_robot);
  m_goal.getRPY(r, p, yaw_wp);

  const double heading_error = unifyAngleRange(yaw_robot - yaw_wp) / M_PI * 180.0;
  return { position_error, isLegal(heading_error) ? heading_error : 0.0 };
}

} // namespace path_tracker

int main(int argc, char **argv)
{
  ros::init(argc, argv, "path_publisher_node");
  path_tracker::PathPublisherNode node;
  ros::spin();
  return 0;
}

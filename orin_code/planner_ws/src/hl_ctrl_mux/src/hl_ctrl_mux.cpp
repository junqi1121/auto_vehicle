#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float32.h>
#include <sensor_msgs/Joy.h>
#include <geometry_msgs/Twist.h>
#include <karcher_local_planner/TrackerCommand.h>
#include <karcher_local_planner/CollisionStatus.h>
#include <karcher_local_planner/force_forward_gate.hpp>
#include <karcher_local_planner/temporary_stop_gate.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

// Preserve a single autonomous output. Override authorization and controller
// command arrive atomically; /cmd_vel_tracker remains available for inspection.
class HlCtrlMux {
  using Clock=std::chrono::steady_clock;
  ros::Publisher output_;
  ros::Subscriber tracker_sub_,collision_sub_,status_sub_,mode_sub_,joy_sub_,limit_sub_,interaction_sub_;
  ros::Timer timer_;
  karcher_local_planner::TrackerCommand tracker_;
  karcher_local_planner::CollisionStatus status_;
  control::ForceForwardGate force_gate_;
  control::TemporaryStopGate temporary_stop_gate_;
  int temporary_stop_button_=1;
  Clock::time_point tracker_time_{},collision_time_{},status_time_{},limit_time_{},mode_time_{};
  int collision_=1,interaction_=-1;
  int a_=0,cancel_=1,brake_axis_=2,brake_button_=-1;
  double limit_=0,joy_timeout_=0.3,safety_timeout_=1.0,command_timeout_=0.3;
  double obstacle_stop_brake_percent_=100.0;
  static double now() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
  bool recent(Clock::time_point time,double timeout) const {
    return time!=Clock::time_point{} && std::chrono::duration<double>(Clock::now()-time).count()<=timeout;
  }
  bool stamped(const ros::Time& stamp,double timeout) const {
    const double age=(ros::Time::now()-stamp).toSec();
    return !stamp.isZero() && age>=-0.1 && age<=timeout;
  }
  void tracker(const karcher_local_planner::TrackerCommand::ConstPtr& msg) { tracker_=*msg; tracker_time_=Clock::now(); }
  void collision(const std_msgs::Int16::ConstPtr& msg) { collision_=msg->data; collision_time_=Clock::now(); }
  void status(const karcher_local_planner::CollisionStatus::ConstPtr& msg) {
    status_=*msg; status_time_=Clock::now();
    if (!msg->healthy) force_gate_.cancel();
  }
  void mode(const std_msgs::Int32::ConstPtr& msg) {
    force_gate_.mode(msg->data==3); temporary_stop_gate_.mode(msg->data==3);
    mode_time_=Clock::now();
  }
  void limit(const std_msgs::Float32::ConstPtr& msg) {
    limit_=std::isfinite(msg->data) && msg->data>=0 ? msg->data:0; limit_time_=Clock::now();
  }
  void interaction(const std_msgs::Int32::ConstPtr& msg) {
    interaction_=msg->data;
    if (interaction_<0 || interaction_>1) force_gate_.cancel();
  }
  void joy(const sensor_msgs::Joy::ConstPtr& msg) {
    const auto button=[&](int index) { return index>=0 && index<static_cast<int>(msg->buttons.size()) && msg->buttons[index]!=0; };
    bool malformed=a_>=static_cast<int>(msg->buttons.size()) ||
        cancel_>=static_cast<int>(msg->buttons.size()) ||
        temporary_stop_button_>=static_cast<int>(msg->buttons.size());
    bool brake=button(cancel_) || button(brake_button_) || button(temporary_stop_button_);
    if (brake_axis_>=0) {
      if (brake_axis_>=static_cast<int>(msg->axes.size()) || !std::isfinite(msg->axes[brake_axis_])) malformed=true;
      else brake=brake || msg->axes[brake_axis_]<0.8;
    }
    if (brake_button_>=static_cast<int>(msg->buttons.size())) malformed=true;
    const double age=msg->header.stamp.isZero()?0:(ros::Time::now()-msg->header.stamp).toSec();
    malformed=malformed || age < -0.1 || age>joy_timeout_;
    temporary_stop_gate_.joy(button(temporary_stop_button_),!malformed);
    force_gate_.joy(button(a_),brake || malformed,now(),joy_timeout_);
  }
  void tick(const ros::TimerEvent&) {
    geometry_msgs::Twist cmd=tracker_.command;
    const bool fresh_command=recent(tracker_time_,command_timeout_) && stamped(tracker_.header.stamp,command_timeout_);
    const bool healthy=recent(status_time_,safety_timeout_) && stamped(status_.header.stamp,safety_timeout_) && status_.healthy;
    const auto known=[](int value) { return value==0 || value==1 || value==3 || value==7; };
    const bool override=!temporary_stop_gate_.requested() && tracker_.force_forward && tracker_.inputs_valid && fresh_command && healthy &&
        known(status_.state) && force_gate_.requested(now(),joy_timeout_) && recent(mode_time_,1.0) &&
        recent(limit_time_,safety_timeout_) && limit_>0 && interaction_>=0 && interaction_<=1;
    const bool normal_stop=!recent(collision_time_,safety_timeout_) || !known(collision_) || collision_==0 || collision_==1;
    control::DrivePermission permission;
    permission.command_fresh=fresh_command; permission.command_valid=tracker_.inputs_valid;
    permission.healthy=healthy; permission.interaction_ok=interaction_>=0 && interaction_<=1;
    permission.obstacle_stop=normal_stop; permission.force_requested=tracker_.force_forward;
    permission.force_authorized=override;
    if (control::mustBrake(permission)) {
      auto non_obstacle_permission=permission;
      non_obstacle_permission.obstacle_stop=false;
      const bool obstacle_only=recent(collision_time_,safety_timeout_) &&
          (collision_==0 || collision_==1) && !control::mustBrake(non_obstacle_permission);
      // Confirmed obstacle stops bypass tanh. Other stop/fault causes retain
      // their original command; obstacle-only hold-A authorization is unchanged.
      cmd.linear.x=obstacle_only ? -obstacle_stop_brake_percent_ : -90.0;
    } else if (temporary_stop_gate_.requested()) {
      // Act on B directly, including the interval before the tracker updates.
      // Zero target speed means active braking, not a zero/coasting actuator command.
      cmd.linear.x=-90.0;
    } else if (!std::isfinite(cmd.linear.x)) cmd.linear.x=-90;
    else if (cmd.linear.x<0) {
      const double gain=2.5,a=std::max(-3.0,cmd.linear.x/100.0);
      cmd.linear.x=std::max(-100.0,100*std::tanh(gain*a)/std::tanh(gain));
    } else cmd.linear.x=std::min(100.0,cmd.linear.x);
    if (!std::isfinite(cmd.angular.z)) cmd.angular.z=0;
    cmd.angular.z=std::max(-45.0,std::min(45.0,cmd.angular.z));
    // Braking changes longitudinal command only: keep live global steering.
    output_.publish(cmd);
  }
public:
  HlCtrlMux(ros::NodeHandle& nh,ros::NodeHandle& pnh) {
    std::string drive,collision_topic,out;
    pnh.param<std::string>("tracker_command_topic",drive,"/path_tracker/drive_command");
    pnh.param<std::string>("collision_detector_topic",collision_topic,"/collision_data");
    pnh.param<std::string>("out_topic",out,"/cmd_ll_ctrl_auto");
    pnh.param("obstacle_stop_brake_percent",obstacle_stop_brake_percent_,100.0);
    if (!std::isfinite(obstacle_stop_brake_percent_) ||
        obstacle_stop_brake_percent_<=0.0 || obstacle_stop_brake_percent_>100.0)
      throw std::runtime_error("obstacle_stop_brake_percent must be in (0,100]");
    // Same source as tracker; roslaunch installs all parameters before nodes start.
    const std::string source="/path_tracker/path_tracker_node/";
    nh.param(source+"force_forward_button",a_,0);
    nh.param(source+"force_forward_cancel_button",cancel_,1);
    nh.param(source+"temporary_stop_button",temporary_stop_button_,1);
    nh.param(source+"force_forward_brake_axis",brake_axis_,2);
    nh.param(source+"force_forward_brake_button",brake_button_,-1);
    nh.param(source+"force_forward_joy_timeout",joy_timeout_,0.3);
    nh.param(source+"control_safety_timeout",safety_timeout_,1.0);
    if (a_<0 || cancel_<0 || temporary_stop_button_<0 || temporary_stop_button_==a_ ||
        brake_axis_<-1 || brake_button_<-1 ||
        !std::isfinite(joy_timeout_) || joy_timeout_<0.1 || joy_timeout_>0.5 ||
        !std::isfinite(safety_timeout_) || safety_timeout_<0.1 || safety_timeout_>1.0)
      throw std::runtime_error("invalid shared force-forward parameters");
    double hz; pnh.param("loop_rate_hz",hz,20.0);
    output_=nh.advertise<geometry_msgs::Twist>(out,1);
    tracker_sub_=nh.subscribe(drive,1,&HlCtrlMux::tracker,this);
    collision_sub_=nh.subscribe(collision_topic,1,&HlCtrlMux::collision,this);
    status_sub_=nh.subscribe("/collision_detector/safety_status",1,&HlCtrlMux::status,this);
    mode_sub_=nh.subscribe("/mode_state",1,&HlCtrlMux::mode,this);
    joy_sub_=nh.subscribe("/joy",1,&HlCtrlMux::joy,this);
    limit_sub_=nh.subscribe("/speed_limit/non_obstacle",1,&HlCtrlMux::limit,this);
    interaction_sub_=nh.subscribe("/interaction/state",1,&HlCtrlMux::interaction,this);
    timer_=nh.createTimer(ros::Duration(1/std::max(1.0,hz)),&HlCtrlMux::tick,this);
    ROS_INFO("HL mux: atomic tracker commands, obstacle-only hold-A gate, stale command brake");
  }
};
int main(int argc,char** argv) {
  ros::init(argc,argv,"hl_ctrl_mux");
  ros::NodeHandle nh,pnh("~"); HlCtrlMux mux(nh,pnh); ros::spin(); return 0;
}

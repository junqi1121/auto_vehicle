#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/Twist.h>

#include <string>
#include <algorithm>  // for std::max

class LlCtrlMux
{
public:
  LlCtrlMux(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : mode_state_(0)
    , has_joy_(false)
    , has_auto_(false)
  {
    // -------- 参数与话题名 --------
    pnh.param<std::string>("mode_state_topic",   mode_state_topic_, "/mode_state");
    pnh.param<std::string>("joy_topic",          joy_topic_,        "/cmd_ll_ctrl_joy");
    pnh.param<std::string>("ll_ctrl_auto_topic", auto_ll_topic_,    "/cmd_ll_ctrl_auto");
    pnh.param<std::string>("out_topic",          out_topic_,        "/cmd_ll_ctrl_raw");

    pnh.param<double>("loop_rate_hz",            loop_rate_hz_,     20.0);  // 发布频率
    pnh.param<bool>("publish_zero_in_manual",    publish_zero_in_manual_, true);

    // -------- ROS 通信 --------
    pub_out_  = nh.advertise<geometry_msgs::Twist>(out_topic_, 100);
    sub_mode_ = nh.subscribe(mode_state_topic_, 100, &LlCtrlMux::modeCb,   this);
    sub_joy_  = nh.subscribe(joy_topic_,        50, &LlCtrlMux::joyCb,    this);
    sub_auto_ = nh.subscribe(auto_ll_topic_,    50, &LlCtrlMux::autoCb,   this);

    // 定时器：统一在固定频率下发布
    double period = 1.0 / std::max(1.0, loop_rate_hz_);
    timer_ = nh.createTimer(ros::Duration(period),
                            &LlCtrlMux::timerCb, this);

    ROS_INFO_STREAM("[ll_ctrl_mux] Ready. out='" << out_topic_
                    << "' mode='"   << mode_state_topic_
                    << "' joy='"    << joy_topic_
                    << "' auto='"   << auto_ll_topic_
                    << "', loop="   << loop_rate_hz_ << " Hz)");
  }

private:
  // ========== 回调：只更新内部状态 ==========
  void modeCb(const std_msgs::Int32::ConstPtr& msg)
  {
    int new_mode = msg->data;  // 0 manual, 1 joy, 2 pause, 3 auto
    if (new_mode != mode_state_) {
      ROS_INFO("[ll_ctrl_mux] Mode: %d -> %d (0=manual,1=joy,2=pause,3=auto)",
               mode_state_, new_mode);
      mode_state_ = new_mode;
      publishZero();
    }
  }

  void joyCb(const geometry_msgs::Twist::ConstPtr& msg)
  {
    last_joy_ = *msg;
    // if(mode_state_==1)
    // {
    //   pub_out_.publish(last_joy_);
    // }
  }

  void autoCb(const geometry_msgs::Twist::ConstPtr& msg)
  {
    last_auto_ = *msg;
    auto_received_ = ros::WallTime::now();
    // std::cout<<last_auto_.angular.z<<"!!!!!!!!!!!!!!!!!!"<<std::endl;
    has_auto_ = true;
    // if(mode_state_==3)
    // {
    //   pub_out_.publish(last_auto_);
    // }
  }

  // ========== 定时器：统一决策 + 发布 ==========
  void timerCb(const ros::TimerEvent&)
  {
    geometry_msgs::Twist cmd;

    switch (mode_state_)
    {
      case 0: // manual 手动模式：一般不发车控，发送 0 或不发看参数
          // publishZero();
        return;

      case 1: // joy 遥控
        // if (!has_joy_) {
        //   // ROS_WARN_THROTTLE(2.0, "[ll_ctrl_mux] Mode=JOY but no joy cmd yet, publish zero.");
        //   publishZero();
        //   return;
        // }
        cmd = last_joy_;
        cmd.angular.z = std::max(-45.0, std::min(45.0, cmd.angular.z));
        has_joy_ = false;
        break;

      case 2: // pause 暂停
        // publishZero();
        return;

      case 3: // auto 自动控制
        // if (!has_auto_) {
        //   ROS_WARN_THROTTLE(2.0, "[ll_ctrl_mux] Mode=AUTO but no auto cmd yet");
        //   publishZero();
        //   return;
        // }
        cmd = last_auto_;
        if (auto_received_.isZero() || (ros::WallTime::now()-auto_received_).toSec()>0.5) {
          cmd.linear.x=-90.0;
          ROS_WARN_THROTTLE(2.0,"Autonomous command expired: braking");
        }
        // double z = cmd.angular.z;
        // cmd.angular.z = cmd.angular.z/M_PI*180;
        has_auto_ = false;
        break;

      default:
        ROS_WARN_THROTTLE(2.0, "[ll_ctrl_mux] Unsupported mode %d, publish zero.", mode_state_);
        // publishZero();
        return;
    }

    pub_out_.publish(cmd);
  }

  void publishZero()
  {
    geometry_msgs::Twist zero;
    pub_out_.publish(zero);
  }

private:
  // -------- 话题名 --------
  std::string mode_state_topic_;
  std::string joy_topic_;
  std::string auto_ll_topic_;
  std::string out_topic_;

  // -------- 参数 --------
  double loop_rate_hz_{50.0};
  bool   publish_zero_in_manual_{true};

  // -------- 状态 --------
  ros::WallTime auto_received_;
  int mode_state_{0};                 // 0 manual, 1 joy, 2 pause, 3 auto
  geometry_msgs::Twist last_joy_;
  geometry_msgs::Twist last_auto_;
  bool has_joy_{false};
  bool has_auto_{false};

  // -------- ROS 句柄 --------
  ros::Publisher  pub_out_;
  ros::Subscriber sub_mode_;
  ros::Subscriber sub_joy_;
  ros::Subscriber sub_auto_;
  ros::Timer      timer_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ll_ctrl_mux");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  LlCtrlMux mux(nh, pnh);
  ros::spin();
  return 0;
}

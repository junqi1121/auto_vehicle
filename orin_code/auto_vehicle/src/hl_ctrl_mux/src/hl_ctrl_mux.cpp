#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Twist.h>
#include <time.h>

enum DesiredMode
{
    DYNAMIC_OBSTACLE_STOP = 0,
    STATIC_OBSTACLE_STOP  = 1,
    ENDPOINT_STOP         = 2,
    OBSTACLE_SLOWDOWN     = 3,
    ENDPOINT_SLOWDOWN     = 4,
    TURNING_SLOWDOWN      = 5,
    CLEAN                 = 6,
    TRANSIT               = 7
};

class LlCtrlMux
{
public:
  LlCtrlMux(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  {
    // 话题名参数
    // pnh.param<std::string>("mode_state_topic",          mode_state_topic_,         "/mode_state");
    // pnh.param<std::string>("joy_topic",                 joy_topic_,                "/cmd_ll_ctrl_joy");
    pnh.param<std::string>("path_tracker_topic",        path_tracker_topic_,       "/cmd_vel_tracker");
    pnh.param<std::string>("collision_detector_topic",  collision_detector_topic_, "/collision_data");
    pnh.param<std::string>("can_speed_topic",           can_speed_topic_,          "/vehicle_speed_kph");
    pnh.param<std::string>("out_topic",                 out_topic_,                "/cmd_ll_ctrl_auto");
    pnh.param<double>("loop_rate_hz", loop_rate_hz_, 10.0);         // 发布频率
    pnh.param<double>("slowdown_ratio", slowdown_ratio_, 0.5);       // 减速倍率（0~1）

    pub_out_       = nh.advertise<geometry_msgs::Twist>(out_topic_, 50);
    // sub_mode_      = nh.subscribe(mode_state_topic_,         50, &LlCtrlMux::modeCb,      this);
    // sub_joy_       = nh.subscribe(joy_topic_,                50, &LlCtrlMux::joyCb,       this);
    sub_tracker_   = nh.subscribe(path_tracker_topic_,       50, &LlCtrlMux::trackerCb,   this);
    sub_collision_ = nh.subscribe(collision_detector_topic_, 50, &LlCtrlMux::collisionCb, this);
    // sub_can_speed_ = nh.subscribe(can_speed_topic_,          50, &LlCtrlMux::canSpeedCb,  this);

    // 定时器：统一发布
    timer_ = nh.createTimer(ros::Duration(1.0 / std::max(1.0, loop_rate_hz_)),
                            &LlCtrlMux::timerCb, this);

    ROS_INFO_STREAM("[ll_ctrl_mux] Ready. out='" << out_topic_
                    // << "' mode='"      << mode_state_topic_
                    // << "' joy='"       << joy_topic_
                    << "' tracker='"   << path_tracker_topic_
                    << "' collision='" << collision_detector_topic_
                    << "' can_speed='" << can_speed_topic_
                    << "', loop=" << loop_rate_hz_ << "Hz, slowdown=" << slowdown_ratio_);
  }

private:
  // ======= 回调仅更新状态，不发布 =======
  // void modeCb(const std_msgs::Int32::ConstPtr& msg)
  // {
  //   int new_mode = msg->data;               // 0 manual, 1 joy, 2 pause, 3 auto
  //   if (new_mode != mode_state_) {
  //     ROS_INFO("[ll_ctrl_mux] Mode: %d -> %d (0=manual,1=joy,2=pause,3=auto)", mode_state_, new_mode);
  //     mode_state_ = new_mode;
  //   }
  // }

  // void joyCb(const geometry_msgs::Twist::ConstPtr& msg)
  // {
  //   last_joy_ = *msg;
  //   has_joy_ = true;
  // }

  void trackerCb(const geometry_msgs::Twist::ConstPtr& msg)
  {
    last_tracker_ = *msg;
    has_tracker_ = true;
  }

  void collisionCb(const std_msgs::Int16::ConstPtr& collision_msg)
  {
    collision_mode_ = static_cast<int>(collision_msg->data);
    has_collision_data_ = true;
  }


  void timerCb(const ros::TimerEvent&)
  {
    geometry_msgs::Twist cmd;
    // cmd.linear.x = 0;
    // 有碰撞/减速信息时优先处理
    if (has_collision_data_) {
      if (collision_mode_ == DYNAMIC_OBSTACLE_STOP || collision_mode_ == STATIC_OBSTACLE_STOP)
      {
        std::cout<<"!!!!!!!!!!!!!!!!!!!"<<std::endl;
        // publishZero();
        cmd.linear.x = -50;
        has_collision_data_ = false;
        pub_out_.publish(cmd);
        
        // sleep(0.1);
        return;
      }
      else if (collision_mode_ == OBSTACLE_SLOWDOWN)
      {
        std::cout<<"-------------------"<<std::endl;

        if (has_tracker_) {
          cmd = last_tracker_;
          cmd.linear.x *= slowdown_ratio_;  // 简单线速衰减
          has_tracker_ = false;
        } 
        // else {
        //   publishZero();
        //   has_collision_data_ = false;
        //   return;
        // }
      }
      else { // CLEAN / TRANSIT / 其它
        if (has_tracker_) {
          cmd = last_tracker_;
        } else {
          publishZero();
          has_collision_data_ = false;
          return;
        }
      }
      has_collision_data_ = false;  // 用一次清一次（按需改为滞留若干周期）
    }
    // else {
    //   // 无碰撞约束，正常跟踪
    //   if (has_tracker_) {
    //     cmd = last_tracker_;
    //   } else {
    //     publishZero();
    //     return;
    //   }
    // }
    pub_out_.publish(cmd);
  }

  void publishZero()
  {
    geometry_msgs::Twist zero;
    pub_out_.publish(zero);
  }

private:
  // 话题名
  std::string  path_tracker_topic_, collision_detector_topic_, can_speed_topic_, out_topic_;

  // 参数
  double loop_rate_hz_{50.0};
  double slowdown_ratio_{0.5};
  bool   publish_zero_in_manual_{true};

  // 状态
  // int   mode_state_{0};     // 0 manual, 1 joy, 2 pause, 3 auto
  int   collision_mode_{0};
  float can_speed_{0.0f};

  geometry_msgs::Twist last_joy_, last_tracker_;
  bool has_tracker_{false}, has_collision_data_{false}, has_can_speed_{false};

  // ROS
  ros::Publisher  pub_out_;
  ros::Subscriber  sub_tracker_, sub_collision_, sub_can_speed_;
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

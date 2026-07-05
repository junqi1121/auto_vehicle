#ifndef KARCHER_CONTROLLER_H_
#define KARCHER_CONTROLLER_H_

#include <ros/ros.h>
#include <ros/console.h>
#include <tf/tf.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>

#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/planner_helpers.h"

#include <iostream>
#include <deque>

class KarcherController
{
public:
    // Constructor
    KarcherController();

    // Destructor
    virtual ~KarcherController(){};

private:
    ros::NodeHandle nh;
    
    ros::Timer timer;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    /******************** Parameters ********************/
    // Controller Frequency
    double controller_frequency_;

    // Vehicle Constraints
    double MAX_SPEED_;                  // max speed of vehicle
    double MIN_SPEED_;                  // min speed of vehicle
    double MAX_STEERING_ANGLE_;
    double WHEELBASE_LENGTH_;                  

    // PID Controller
    double Kp_;
    double Ki_;
    double Kd_;
    double dt_;

    // Stanley Controller
    int NUM_LOOKAHEAD_POINTS_;
    double STANLEY_OVERALL_GAIN_;
    double TRACK_ERROR_GAIN_;
    double MIN_POINTS_SEPARATION_;
    double MAX_POINTS_SEPARATION_;
    double ERROR_VALUE_ = -9999.99;

    /******************** Class Variables ********************/
    // Flags
    bool odom_flag_;                    // check if odom data received

    // Vehicle States
    VehicleState current_state_;         // current baselink state of vehicle
    VehicleState frontaxle_state_;       // current frontaxle state of vehicle
    double error_v_, error_v_prev_;
    double I_v_ = 0;

    // Paths
    std::deque<Waypoint> local_trajectory_;

    /******************** Subscribers and Publishers ********************/
    // Subscribers
    ros::Subscriber odom_sub_;
    ros::Subscriber local_trajectory_sub_;

    // Publishers
    ros::Publisher cmd_vel_pub_;
    ros::Publisher steering_angle_pub_;
    ros::Publisher cross_track_error_pub_;

    /******************** Functions ********************/
    // Main Function 
    void mainTimerCallback(const ros::TimerEvent& timer_event);

    // Callbacks
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    void localTrajectoryCallback(const nav_msgs::Path::ConstPtr& local_trajectory_msg);
    void steeringAngleCallback(const std_msgs::Float64::ConstPtr& steering_angle_msg);

    // Functions for publishing results
    void publishCmdVel();

    // Controller functions
    void updateVehicleFrontaxleState();
    double calculateSteeringAngle();
    double calculateSpeed();
};

#endif  // KARCHER_CONTROLLER_H_
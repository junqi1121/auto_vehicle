#ifndef BEHAVIOUR_PLANNER_H_
#define BEHAVIOUR_PLANNER_H_

#include <ros/ros.h>
#include <ros/console.h>
#include <tf/tf.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int16.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseStamped.h>

#include <math.h>
#include <vector>

#include "karcher_local_planner/Waypoint.h"
#include "karcher_local_planner/WaypointArray.h"

#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/planner_helpers.h"

class BehaviourPlanner
{
public:
    // Constructor
    BehaviourPlanner();
    // Destructor
    virtual ~BehaviourPlanner(){};

private:
    ros::NodeHandle nh;

    ros::Timer timer;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    /******************** Parameters ********************/
    // Hyperparameter
    double planning_frequency_;

    // Speed settings
    double TRANSIT_SPEED_;
    double CLEAN_SPEED_;

    // Thresholds
    double ANGLE_DIFF_THRESHOLD_;
    double DYNAMIC_OBSTACLE_WAIT_TIME_;     // wait time when dynamic obstacle detected
    double ENDPOINT_STOP_RADIUS_;           
    double ENDPOINT_SLOWDOWN_RADIUS_;
    double TURNING_SLOWDOWN_RADIUS_;
    
    /******************** Class Variables ********************/
    // Flags
    bool odom_flag_;
    bool collision_data_flag_;     // to ensure that we are getting the mode from collision detector node

    // Vehicle State
    VehicleState current_state_;

    // Paths
    std::vector<Waypoint> global_path_;     // store global path
    std::vector<Waypoint> turning_points_;  // store turning points
    Waypoint endpoint_;                      // endpoint of global path 

    enum DesiredMode
    {
        DYNAMIC_OBSTACLE_STOP,  // stop and wait for DYNAMIC_OBSTACLE_WAIT_TIME_
        STATIC_OBSTACLE_STOP,   // stop 
        ENDPOINT_STOP,          // stop at end of path
        OBSTACLE_SLOWDOWN,      // slowdown near obstacles
        ENDPOINT_SLOWDOWN,      // slowdown near endpoint
        TURNING_SLOWDOWN,       // slowdown near turning point
        CLEAN,                  // normal speed in cleaning mode
        TRANSIT                 // normal speed in transit mode -- all other cases
    };

    // Mode choices
    int collision_mode_;  // desired mode from collision detector node
    int waypoint_mode_;   // desired mode for current position relative to special waypoints (i.e. endpoint; turning points; cleaning points)    

    // Bookkeeping
    int dynamic_obstacle_counter_ = 0;

    // Store distances
    double distance_to_endpoint_;
    double distance_to_turning_point_;

    /******************** Subscribers and Publishers ********************/
    // Subscribers
    ros::Subscriber odom_sub_;
    ros::Subscriber global_path_sub_;
    ros::Subscriber collision_data_sub_;

    // Publisher
    ros::Publisher behaviour_pub_;

    /******************** Functions ********************/
    // Main Function 
    void mainTimerCallback(const ros::TimerEvent& timer_event);
    
    // Callbacks
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    void globalPathCallback(const karcher_local_planner::WaypointArray::ConstPtr& global_path_msg);
    void collisionDetectorCallback(const std_msgs::Int16::ConstPtr& collision_msg);

    // Functions
    void checkSpecialWaypoints();
    void publishBehaviour();
};

#endif  // BEHAVIOUR_PLANNER_H_
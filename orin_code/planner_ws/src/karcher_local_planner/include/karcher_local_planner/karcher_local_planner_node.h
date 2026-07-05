#ifndef KARCHER_LOCAL_PLANNER_NODE_H_
#define KARCHER_LOCAL_PLANNER_NODE_H_

#include <ros/ros.h>
#include <ros/console.h>
#include <tf/tf.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float64.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "karcher_local_planner/Waypoint.h"
#include "karcher_local_planner/WaypointArray.h"
#include <autoware_msgs/DetectedObject.h>
#include <autoware_msgs/DetectedObjectArray.h>

#include "karcher_local_planner/planner_helpers.h"
#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/detected_object.h"
#include "karcher_local_planner/matrix.h"
#include "karcher_local_planner/polygon.h"
#include "karcher_local_planner/visualization_helpers.h"

// #include <obstacle_detector/Obstacles.h>

#include <iostream>
#include <fstream>
#include <limits>
#include <vector>
#include <deque>

class KarcherLocalPlannerNode
{
public:
    // Constructor
    KarcherLocalPlannerNode();

    // Destructor
    virtual ~KarcherLocalPlannerNode(){};

private:
    ros::NodeHandle nh;
    
    ros::Timer timer;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    /******************** Parameters ********************/
    // Hyperparameter
    double planning_frequency_;

    // Vehicle Dimensions
    double VEHICLE_WIDTH_;        
    double VEHICLE_LENGTH_;
    double WHEELBASE_LENGTH_;

    // Vehicle Constraints
    double MAX_SPEED_;                  // max speed of vehicle
    double MIN_SPEED_;                  // min speed of vehicle
    double MAX_ACCELERATION_;           // max acceleration of vehicle
    double MAX_DECELERATION_;           // max deceleration of vehicle
    double MAX_STEERING_ANGLE_;         // max steering angle of vehicle

    // Vehicle Footprint
    double LONG_SAFETY_MARGIN_;         // longitudinal safety margin of vehicle footprint
    double LAT_SAFETY_MARGIN_;          // lateral safety margin of vehicle footprint

    // Roll-out Generation
    double MIN_PLANNING_DISTANCE_;      // minimum planning distance
    int NUM_ROLL_OUTS_;                 // number of roll-outs not including the central roll-out (this number should be even)
    double PATH_DENSITY_;               // distance between consecutive waypoints 
    double ROLL_OUT_DENSITY_;           // separation between adjacent roll-outs
    double CAR_TIP_MARGIN_;             // length of car tip margin
    double ROLL_IN_MARGIN_;             // length of roll in margin
    double ROLL_IN_SPEED_FACTOR_;       // speed factor used to adjust roll in margin
    double SAMPLING_IN_MARGIN_;         // length of roll in margin (??)
    double SAMPLING_OUT_MARGIN_;        // length of roll in margin (??)

    // Smoothing Weights
    double SMOOTH_DATA_WEIGHT_; 
    double SMOOTH_WEIGHT_;
    double SMOOTH_TOLERANCE_;

    // Cost Function Weights
    double CENTER_WEIGHT_;
    double TRANSITION_WEIGHT_;
    double CURVATURE_WEIGHT_;

    // Seclected Trajectory 
    int MIN_SELECTED_POINTS_;
    int MAX_SELECTED_POINTS_;

    // Stanley Controller
    int NUM_LOOKAHEAD_POINTS_;
    double STANLEY_OVERALL_GAIN_;
    double TRACK_ERROR_GAIN_;
    double ERROR_VALUE_ = -9999.99;
    double MIN_POINTS_SEPARATION_;
    double MAX_POINTS_SEPARATION_;

    /******************** Class Variables ********************/
    // Flags
    bool odom_flag_;                // check if odom data received
    bool behaviour_flag_;           // check if desired speed from behaviour planner received

    // Vehicle States
    VehicleState current_state_;         // current baselink state of vehicle
    VehicleState frontaxle_state_;       // current frontaxle state of vehicle
    Waypoint start_state_;               // start state to be used for generating roll-outs

    // Obstacles
    // std::vector<BoxObstacle> box_obstacles_;
    std::vector<DetectedObject> detected_objects_;

    // Paths
    std::vector<Waypoint> global_path_;
    std::vector<Waypoint> extracted_path_;
    std::vector<std::vector<Waypoint>> roll_outs_;
    std::deque<Waypoint> selected_path_;

    // Roll-out
    std::vector<PathCost> rollout_costs_;
    PathCost best_rollout_;

    // TODO
    int prev_trajectory_index_;      // keep track of index previously selected roll-out (for calculating transition cost)     
    double desired_speed_;           // reference speed by behaviour planner
    int min_index_;

    // For Writing Output to Files
    Waypoint prev_wp;
    double prev_speed;
    double total_time;
    double total_distance;
    std::ofstream xy_file, vs_file, vt_file, ks_file;

    /******************** Subscribers and Publishers ********************/
    // Subscribers
    ros::Subscriber odom_sub_;
    ros::Subscriber detected_objects_sub_;
    ros::Subscriber global_path_sub_;
    ros::Subscriber behaviour_sub_;

    // Publishers
    ros::Publisher current_pose_rviz_pub_;
    ros::Publisher car_footprint_rviz_pub_;
    ros::Publisher safety_box_rviz_pub_;
    ros::Publisher global_path_rviz_pub_;
    ros::Publisher extracted_path_rviz_pub_;
    ros::Publisher roll_outs_rviz_pub_;
    ros::Publisher weighted_trajectories_rviz_pub_;
    ros::Publisher selected_path_rviz_pub_;
    ros::Publisher local_trajectory_pub_;
    ros::Publisher cmd_vel_pub_;

    /******************** Functions ********************/
    // Main Function 
    void mainTimerCallback(const ros::TimerEvent& timer_event);

    // Callbacks
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    void detectedObjectsCallback(const autoware_msgs::DetectedObjectArray::ConstPtr& detected_objects_msg);
    void globalPathCallback(const karcher_local_planner::WaypointArray::ConstPtr& global_path_msg);
    void behaviourCallback(const std_msgs::Float64::ConstPtr& behaviour_msg);

    // Functions for publishing results
    void publishCmdVel();

    // Local Planning functions
    void updateStartState();
    bool extractGlobalPathSection();
    void generateRollOuts();
    void checkCollisions();
    void assignCosts();
    bool insertSelectedWaypoints();
    void generateSpeedProfile();
    bool checkFeasibility();
    void visualizeResults();
    void publishLocalTrajectory();

    // Stanley Controller Functions
    void updateVehicleFrontaxleState();
    double calculateSteeringAngle();
};

#endif  // KARCHER_LOCAL_PLANNER_NODE_H_
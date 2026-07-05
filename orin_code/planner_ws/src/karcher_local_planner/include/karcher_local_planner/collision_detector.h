#ifndef COLLISION_DETECTOR_H_
#define COLLISION_DETECTOR_H_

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
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Point32.h>
#include <geometry_msgs/PolygonStamped.h>
#include <geometry_msgs/Twist.h>
// #include <obstacle_detector/Obstacles.h>
#include <math.h>
#include <vector>

// zbl sbljq
// #include <autoware_msgs/DetectedObject.h>
// #include <autoware_msgs/DetectedObjectArray.h>
#include <jsk_recognition_msgs/BoundingBoxArray.h>
#include <jsk_recognition_msgs/BoundingBox.h>

#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/detected_object.h"
#include "karcher_local_planner/planner_helpers.h"
#include "karcher_local_planner/matrix.h"
#include "karcher_local_planner/polygon.h"

class CollisionDetector
{
public:
    // Constructor
    CollisionDetector();

    // Destructor
    virtual ~CollisionDetector(){};

private:
    ros::NodeHandle nh;

    ros::Timer timer;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    std::string map_frame_;
    std::string robot_frame_;

    /******************** Parameters ********************/
    // Planning Frequency
    double planning_frequency_;

    // Time Settings
    double LOOKAHEAD_TIME_;
    double DELTA_T_;

    // Thresholds
    double SPEED_THRESHOLD_;            // min speed of buggy to be used for forward projection
    double DYNAMIC_OBSTACLE_SPEED_;     // speed threshold of dynamic obstacle
    double COLLISION_TIME_THRESHOLD_;   // time threshold to stop
    double SAFETY_MARGIN_;              // surrounding safety margin
    double BACK_SAFETY_MARGIN_;         // back lidar safety margin
    
    // Vehicle Dimensions
    double VEHICLE_WIDTH_;        
    double VEHICLE_LENGTH_;
    double WHEELBASE_LENGTH_;

    /******************** Class Variables ********************/
    // Flags 
    bool odom_flag_;

    // Vehicle States
    VehicleState current_state_;
    VehicleState frontaxle_state_;
    VehicleState base_link_state_;
    VehicleState COG_state_;

    // Obstacles
    // std::vector<BoxObstacle> obstacles_;
    std::vector<DetectedObject> detected_objects_;

    // Paths
    std::vector<Waypoint> predicted_path_;
    std::vector<Waypoint> dynamic_obstacle_path_;

    // Get current steering angle from local planner
    double current_steering_angle_;
    int collision_data_{7};


    enum DesiredMode
    {
        DYNAMIC_OBSTACLE_STOP,  // stop and wait for DYNAMIC_OBSTACLE_WAIT_TIME_
        STATIC_OBSTACLE_STOP,   // stop 
        ENDPOINT_STOP,          // to stop at end of path
        OBSTACLE_SLOWDOWN,      // slowdown near obstacles
        ENDPOINT_SLOWDOWN,      // slowdown near endpoint
        TURNING_SLOWDOWN,       // slowdown near turning point
        CLEAN,                  // normal speed in cleaning mode
        TRANSIT                 // normal speed in transit mode -- all other cases
    };

    /******************** Subscribers and Publishers ********************/
    // Subscribers
    ros::Subscriber odom_sub_;
    ros::Subscriber encoder_odom_sub_;
    // ros::Subscriber obstacles_sub_;
    ros::Subscriber detected_objects_sub_;
    ros::Subscriber cmd_vel_out_sub_;

    // Publishers
    ros::Publisher collision_data_pub_;
    ros::Publisher virtual_bumper_rviz_pub_;
    ros::Publisher dynamic_obstacle_path_pub_;
    ros::Publisher marker_pub_;

    /******************** Functions ********************/
    // Main Function
    void mainTimerCallback(const ros::TimerEvent& timer_event);
    
    // Callbacks
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    void encoderOdomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    // void obstaclesCallback(const obstacle_detector::Obstacles::ConstPtr& obstacle_msg);
    // zbl sbljq
    // void detectedObjectsCallback(const autoware_msgs::DetectedObjectArray::ConstPtr& detected_objects_msg);
    void detectedObjectsCallback(const jsk_recognition_msgs::BoundingBoxArray::ConstPtr& detected_objects_msg);

    void cmdVelOutCallback(const geometry_msgs::Twist::ConstPtr& cmd_vel_out_msg);

    // Functions
    void detectObstaclesInPredictedPath();
    void projectDynamicObstaclePath(const BoxObstacle& dynamic_obstacle);
    void publishDynamicObstaclePath();

    VehicleState getLinkPosition(const VehicleState& state, const double& link_length);
    VehicleState getRearFromFrontAxle(const VehicleState& front_link_state, const double& L);
    VehicleState getFrontAxleFromBaselink(const VehicleState& baselink_state, const double& L);
    VehicleState getCOGFromBaselink(const VehicleState& baselink_state, const double& Lr);
    void projectFuturePath(const VehicleState& state, std::vector<Waypoint>& predicted_path);
    VehicleState getNextKinematicModelState(const VehicleState& state);
    // bool checkForCollision(const Waypoint& predicted_state, const BoxObstacle& obstacle, const double& vehicle_width, 
    //                                         const double& vehicle_length, const double& wheelbase_length, const double& safety_margin);
    bool checkForCollision(const Waypoint& predicted_state, const Polygon& obstacle, const double& vehicle_width, 
                                            const double& vehicle_length, const double& wheelbase_length, const double& safety_margin);
    void publishPredictedTrajectoryAsPolygon(const std::vector<Waypoint>& path, double vehicle_width, double SAFETY_MARGIN,
                                            double height);
    std::vector<geometry_msgs::Point32> getBothSidesPoints(double x, double y, double yaw, double width, double margin,
                                                            double height);
};

#endif // COLLISION_DETECTOR_H_
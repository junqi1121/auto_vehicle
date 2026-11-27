#ifndef COLLISION_DETECTOR_H_
#define COLLISION_DETECTOR_H_

#include <ros/ros.h>
#include <ros/console.h>
#include <tf/tf.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Int16.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <karcher_local_planner/occupancy_grid_collision.hpp>
#include <karcher_local_planner/road_boundary_layer.hpp>
#include <visualization_msgs/MarkerArray.h>
#include <chrono>
#include <karcher_local_planner/CollisionStatus.h>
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
    using Clock = std::chrono::steady_clock;
    struct PathProjection
    {
        size_t segment{0};
        double x{0}, y{0}, heading{0}, distance{0};
    };
    nav_msgs::Path local_path_, global_path_;
    Clock::time_point odom_received_, objects_received_, steering_received_;
    Clock::time_point local_path_received_, global_path_received_, clear_since_;
    ros::Time odom_stamp_, objects_stamp_, pose_stamp_;
    bool objects_valid_{false}, stop_latched_{false}, clearing_{false};
    bool global_progress_valid_{false};
    size_t global_progress_{0};
    bool follow_tracker_path_{true};
    bool require_local_path_{false};
    double path_sample_distance_, min_preview_distance_, path_timeout_, odom_timeout_;
    double obstacles_timeout_, steering_timeout_, tf_timeout_, clear_hold_time_;
    double stop_release_margin_, max_path_deviation_, progress_search_distance_;
    double front_stop_buffer_, speed_distance_gain_;
    double front_join_distance_{1.0}, front_join_search_distance_{4.0};
    std::vector<double> predicted_distances_;
    preview::Point measured_rear_{};
    ros::Subscriber local_path_sub_, global_path_sub_, replan_active_sub_;
    bool replan_active_{false};
    Clock::time_point replan_active_received_{};
    void replanActiveCallback(const std_msgs::Bool::ConstPtr& msg);
    // Optional DT warning input; this node remains the only collision publisher.
    ros::Subscriber dt_collision_state_sub_;
    bool dt_collision_enabled_{false};
    int dt_collision_state_{-1};
    double dt_collision_timeout_{1.0};
    Clock::time_point dt_collision_received_{};
    void dtCollisionStateCallback(const std_msgs::Int8::ConstPtr& msg);
    ros::Publisher prediction_markers_pub_;
    geometry_msgs::Polygon virtual_bumper_outline_;
    double bumper_line_width_{0.12}, bumper_height_offset_{0.0}, current_pose_z_{0};
    double visualization_z_{0.0}, collision_point_size_{0.35};
    std::string last_decision_reason_;
    ros::Publisher decision_status_pub_, safety_status_pub_;
    uint32_t decision_sequence_{0};
    std::string obstacle_source_;
    bool use_grid_{false}, use_boxes_{true}, grid_valid_{false}, grid_health_{false};
    bool grid_unknown_is_obstacle_{false}, blocking_cell_valid_{false};
    ros::Subscriber grid_sub_, grid_health_sub_;
    nav_msgs::OccupancyGrid::ConstPtr grid_;
    preview::ObstacleGridMap grid_map_;
    preview::RoadBoundaryLayer boundary_;
    bool boundary_stop_latched_{false};
    preview::GridPolygon blocking_cell_{};
    int grid_threshold_{50}, max_grid_cells_{500000}, max_grid_cell_checks_{6000000};
    std::size_t grid_cell_checks_{0};
    void gridCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg);
    void layersCallback(const karcher_local_planner::ObstacleGridLayers::ConstPtr& msg);
    void gridHealthCallback(const std_msgs::Bool::ConstPtr& msg);

    bool fresh(const Clock::time_point& received, const ros::Time& stamp, double timeout) const;
    void localPathCallback(const nav_msgs::Path::ConstPtr& path);
    void globalPathCallback(const nav_msgs::Path::ConstPtr& path);
    bool preparePath(const nav_msgs::Path& input, nav_msgs::Path& output);
    bool buildPathPrediction(double horizon);
    bool buildSteeringPrediction(double horizon);
    void buildAxlePrediction();
    bool projectOnPath(const nav_msgs::Path& path, double x, double y, double heading,
                       size_t begin, size_t end, PathProjection& projection) const;
    bool appendRoute(const nav_msgs::Path& path, const PathProjection& projection, double horizon);
    bool appendPrediction(double x, double y, double heading, double horizon);
    Polygon footprint(const Waypoint& pose) const;
    void publishState(int state);
    void publishDecision(int state, const std::string& reason, double contact=-1,
                         double stop_distance=-1, double horizon=-1, double prediction_speed=-1, bool healthy=false);
    void publishPredictionMarkers(int collision_index, bool valid);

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
    double SAFETY_MARGIN_;              // existing front padding scale
    double LATERAL_SAFETY_MARGIN_;      // extra metres on each side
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

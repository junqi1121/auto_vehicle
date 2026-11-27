#include "karcher_local_planner/collision_detector.h"
#include <karcher_local_planner/axle_path.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <sstream>

namespace
{
template<typename T>
void requiredParam(const ros::NodeHandle& node, const char* name, T& value)
{
    // Parameter reads must execute in Release builds too. ROS_ASSERT removes
    // its entire expression under NDEBUG, including a getParam() side effect.
    if (!node.getParam(name, value))
        throw std::runtime_error("Missing or invalid ROS parameter: " + node.resolveName(name));
}
}

// Constructor
CollisionDetector::CollisionDetector() : tf_listener(tf_buffer)
{
    ros::NodeHandle private_nh("~");
    map_frame_ = "map";
    robot_frame_ = "front_link";

    // Subscribing Topics
    std::string odom_topic_;
    std::string encoder_odom_topic_;
    // std::string obstacles_topic_;
    std::string detected_objects_topic_;
    std::string cmd_vel_out_topic_;

    // Publishing Topics
    std::string collision_data_topic_;
    std::string virtual_bumper_rviz_topic_;
    std::string dynamic_obstacle_path_topic_;


    /******************** Parameters from launch file ********************/
    // Topic names
    requiredParam(private_nh, "odom_topic", odom_topic_);
    requiredParam(private_nh, "encoder_odom_topic", encoder_odom_topic_);
    // ROS_ASSERT(private_nh.getParam("obstacles_topic", obstacles_topic_));
    requiredParam(private_nh, "detected_objects_topic", detected_objects_topic_);
    requiredParam(private_nh, "cmd_vel_out_topic", cmd_vel_out_topic_);

    requiredParam(private_nh, "collision_data", collision_data_topic_);
    requiredParam(private_nh, "virtual_bumper_rviz_topic", virtual_bumper_rviz_topic_);
    requiredParam(private_nh, "dynamic_obstacle_path_topic", dynamic_obstacle_path_topic_);

    // Planning Frequency
    requiredParam(private_nh, "planning_frequency", planning_frequency_);

    // Time Settings
    requiredParam(private_nh, "lookahead_time", LOOKAHEAD_TIME_);
    requiredParam(private_nh, "delta_t", DELTA_T_);

    // Thresholds
    requiredParam(private_nh, "speed_threshold", SPEED_THRESHOLD_);
    requiredParam(private_nh, "dynamic_obstacle_speed", DYNAMIC_OBSTACLE_SPEED_);
    requiredParam(private_nh, "collision_time_threshold", COLLISION_TIME_THRESHOLD_);
    requiredParam(private_nh, "safety_margin", SAFETY_MARGIN_);
    private_nh.param("lateral_safety_margin", LATERAL_SAFETY_MARGIN_, 0.10);
    requiredParam(private_nh, "back_safety_margin", BACK_SAFETY_MARGIN_);
    
    // Vehicle Dimensions
    requiredParam(private_nh, "vehicle_width", VEHICLE_WIDTH_);
    requiredParam(private_nh, "vehicle_length", VEHICLE_LENGTH_);
    requiredParam(private_nh, "wheelbase_length", WHEELBASE_LENGTH_);
    
    private_nh.param<std::string>("obstacle_source", obstacle_source_, "boxes");
    if (obstacle_source_!="grid" && obstacle_source_!="boxes" && obstacle_source_!="both")
        throw std::runtime_error("obstacle_source must be grid, boxes or both");
    use_grid_=obstacle_source_!="boxes"; use_boxes_=obstacle_source_!="grid";
    private_nh.param("grid_unknown_is_obstacle",grid_unknown_is_obstacle_,false);
    private_nh.param("grid_occupied_threshold",grid_threshold_,50);
    private_nh.param("max_grid_cells",max_grid_cells_,500000);
    private_nh.param("max_grid_cell_checks",max_grid_cell_checks_,6000000);
    if (grid_threshold_<1 || grid_threshold_>100 || max_grid_cells_<1 || max_grid_cells_>1000000 ||
        max_grid_cell_checks_<1000 || max_grid_cell_checks_>20000000)
        throw std::runtime_error("Invalid collision occupancy-grid configuration");
    // Route geometry and input watchdogs; path messages arrive at 2 Hz.
    private_nh.param("path_sample_distance", path_sample_distance_, 0.2);
    private_nh.param("min_preview_distance", min_preview_distance_, 3.0);
    private_nh.param("path_timeout", path_timeout_, 1.0);
    private_nh.param("odom_timeout", odom_timeout_, 1.0);
    private_nh.param("obstacles_timeout", obstacles_timeout_, 1.0);
    private_nh.param("steering_timeout", steering_timeout_, 0.5);
    private_nh.param("tf_timeout", tf_timeout_, 1.0);
    private_nh.param("clear_hold_time", clear_hold_time_, 0.3);
    private_nh.param("stop_release_margin", stop_release_margin_, 1.0);
    private_nh.param("front_stop_buffer", front_stop_buffer_, 3.0);
    private_nh.param("speed_distance_gain", speed_distance_gain_, 0.8);
    private_nh.param("bumper_line_width",bumper_line_width_,0.12);
    private_nh.param("bumper_height_offset",bumper_height_offset_,0.0);
    private_nh.param("visualization_z",visualization_z_,0.0);
    private_nh.param("collision_point_size",collision_point_size_,0.35);
    if (!std::isfinite(bumper_line_width_) || bumper_line_width_<=0 || bumper_line_width_>0.5 ||
        !std::isfinite(bumper_height_offset_) || !std::isfinite(visualization_z_) ||
        !std::isfinite(collision_point_size_) || collision_point_size_<=0 || collision_point_size_>2)
        throw std::runtime_error("invalid bumper visualization settings");
    private_nh.param("max_path_deviation", max_path_deviation_, 2.0);
    private_nh.param("progress_search_distance", progress_search_distance_, 30.0);
    private_nh.param("front_join_distance",front_join_distance_,1.0);
    private_nh.param("front_join_search_distance",front_join_search_distance_,4.0);
    const double positive[] = {planning_frequency_, LOOKAHEAD_TIME_, DELTA_T_,
        SPEED_THRESHOLD_, COLLISION_TIME_THRESHOLD_, VEHICLE_WIDTH_, VEHICLE_LENGTH_,
        WHEELBASE_LENGTH_, path_sample_distance_, min_preview_distance_, path_timeout_,
        odom_timeout_, obstacles_timeout_, steering_timeout_, tf_timeout_,
        max_path_deviation_, progress_search_distance_,front_join_distance_,front_join_search_distance_};
    for (double value : positive)
        if (!std::isfinite(value) || value <= 0.0)
            throw std::runtime_error("Collision detector parameters must be finite and positive");
    if (!std::isfinite(clear_hold_time_) || clear_hold_time_ < 0.0 ||
        !std::isfinite(stop_release_margin_) || stop_release_margin_ < 0.0 ||
        !std::isfinite(front_stop_buffer_) || front_stop_buffer_ < 0.0 ||
        !std::isfinite(speed_distance_gain_) || speed_distance_gain_ <= 0.0 || speed_distance_gain_ > 1.0 ||
        !std::isfinite(SAFETY_MARGIN_) || SAFETY_MARGIN_ < 0.0 ||
        !std::isfinite(LATERAL_SAFETY_MARGIN_) || LATERAL_SAFETY_MARGIN_ < 0.0 ||
        !std::isfinite(BACK_SAFETY_MARGIN_) || BACK_SAFETY_MARGIN_ < 0.0 ||
        front_join_search_distance_<front_join_distance_ || front_join_search_distance_>10 ||
        COLLISION_TIME_THRESHOLD_ > LOOKAHEAD_TIME_ || VEHICLE_LENGTH_ < WHEELBASE_LENGTH_ ||
        path_sample_distance_ < 0.02 || path_sample_distance_ > 0.5)
        throw std::runtime_error("Invalid collision detector geometry/timing configuration");
    if (use_grid_) path_sample_distance_=std::min(path_sample_distance_,0.15);
    std::string local_path_topic, global_path_topic;
    private_nh.param<std::string>("local_path_topic", local_path_topic, "/path_tracker/planning/local_path");
    private_nh.param<std::string>("global_path_topic", global_path_topic, "/path_tracker/planning/global_path");
    private_nh.param("follow_tracker_path", follow_tracker_path_, true);
    private_nh.param("require_local_path", require_local_path_, false);
    local_path_sub_ = nh.subscribe(local_path_topic, 1, &CollisionDetector::localPathCallback, this);
    global_path_sub_ = nh.subscribe(global_path_topic, 1, &CollisionDetector::globalPathCallback, this);

    // DT states use different numbers from /collision_data. Merge them only
    // at publishDecision(), after the existing geometric/fault checks finish.
    std::string dt_collision_topic;
    private_nh.param("dt_collision_enabled", dt_collision_enabled_, false);
    private_nh.param<std::string>("dt_collision_state_topic", dt_collision_topic, "/dt/collision_state");
    private_nh.param("dt_collision_timeout", dt_collision_timeout_, 1.0);
    if (!std::isfinite(dt_collision_timeout_) || dt_collision_timeout_<0.2 ||
        dt_collision_timeout_>5.0 || dt_collision_topic.empty())
        throw std::runtime_error("Invalid DT collision topic/timeout (must be 0.2..5 seconds)");
    if (dt_collision_enabled_)
        dt_collision_state_sub_ = nh.subscribe(dt_collision_topic, 1,
            &CollisionDetector::dtCollisionStateCallback, this, ros::TransportHints().tcpNoDelay());

    /******************** Subscribe and Advertise ********************/
    // Subscribe
    odom_sub_ = nh.subscribe(odom_topic_, 1, &CollisionDetector::odomCallback, this);
    encoder_odom_sub_ = nh.subscribe(encoder_odom_topic_, 1, &CollisionDetector::encoderOdomCallback, this);
    // obstacles_sub_ = nh.subscribe(obstacles_topic_, 1, &CollisionDetector::obstaclesCallback, this);
    if (use_boxes_) detected_objects_sub_ = nh.subscribe(detected_objects_topic_, 1, &CollisionDetector::detectedObjectsCallback, this);
    cmd_vel_out_sub_ = nh.subscribe(cmd_vel_out_topic_, 1, &CollisionDetector::cmdVelOutCallback, this);
    // Activity affects the existing ego marker only; collision decisions and
    // the independent 1.75 m/s speed-cap consumer remain unchanged.
    replan_active_sub_ = nh.subscribe("/replan_manager/replan_active", 1,
                                     &CollisionDetector::replanActiveCallback, this);

    if (use_grid_)
    {
        std::string grid_topic, health_topic;
        private_nh.param<std::string>("obstacle_grid_topic",grid_topic,"/local_obstacles/grid");
        private_nh.param<std::string>("obstacle_grid_valid_topic",health_topic,"/local_obstacles/valid");
        boundary_.configure(private_nh,map_frame_,use_grid_);
        if (boundary_.enabled())
            grid_sub_=nh.subscribe(boundary_.topic(),1,&CollisionDetector::layersCallback,this);
        else
            grid_sub_=nh.subscribe(grid_topic,1,&CollisionDetector::gridCallback,this);
        grid_health_sub_=nh.subscribe(health_topic,1,&CollisionDetector::gridHealthCallback,this);
    }
    // Advertise
    collision_data_pub_ = nh.advertise<std_msgs::Int16>(collision_data_topic_, 1, true);
    virtual_bumper_rviz_pub_ = nh.advertise<geometry_msgs::PolygonStamped>(virtual_bumper_rviz_topic_, 1);
    dynamic_obstacle_path_pub_ = nh.advertise<nav_msgs::Path>(dynamic_obstacle_path_topic_, 1);
    marker_pub_ = nh.advertise<visualization_msgs::Marker>("/ego_box", 1);
    prediction_markers_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/collision_detector/prediction_markers", 1);
    decision_status_pub_ = private_nh.advertise<std_msgs::String>("status", 1, true);
    safety_status_pub_ = private_nh.advertise<karcher_local_planner::CollisionStatus>("safety_status",1,true);
    // Timer
    timer = nh.createTimer(ros::Duration(1.0 / planning_frequency_), &CollisionDetector::mainTimerCallback, this);

    /******************** Initialize Class Variables ********************/ 
    odom_flag_ = false;

    current_steering_angle_ = 0;

    ROS_INFO("Collision Detector: Ready. Prediction=%s, independent of vehicle mode.",
             follow_tracker_path_ ? "tracker route" : "steering");
};

void CollisionDetector::replanActiveCallback(const std_msgs::Bool::ConstPtr& msg)
{
    replan_active_=msg->data;
    replan_active_received_=Clock::now();
}

void CollisionDetector::dtCollisionStateCallback(const std_msgs::Int8::ConstPtr& msg)
{
    // Headerless Int8 freshness is measured with a monotonic receipt clock.
    // Preserve invalid values for diagnostics; they never count as clear.
    dt_collision_state_=msg->data;
    dt_collision_received_=Clock::now();
}

void CollisionDetector::mainTimerCallback(const ros::TimerEvent& timer_event)
{
    const bool odom_ok = odom_flag_ && fresh(odom_received_, odom_stamp_, odom_timeout_) &&
        fresh(odom_received_, pose_stamp_, tf_timeout_);
    const bool objects_ok = !use_boxes_ ||
        (objects_valid_ && fresh(objects_received_, objects_stamp_, obstacles_timeout_));
    // Grid health is an explicit validity signal, not a periodic heartbeat.
    // Reuse the last valid grid without any age-based expiry.
    const bool grid_ok = !use_grid_ || (grid_valid_ && grid_ && grid_health_ && boundary_.ready());
    const bool steering_ok = follow_tracker_path_ || fresh(steering_received_, ros::Time(0), steering_timeout_);
    if (!odom_ok || !objects_ok || !grid_ok || !steering_ok)
    {
        ROS_WARN_THROTTLE(2.0, "Collision detector input invalid/stale: odom=%d objects=%d grid=%d steering=%d",
                          odom_ok, objects_ok, grid_ok, steering_ok);
        clearing_ = false; blocking_cell_valid_=false; grid_cell_checks_=0;
        publishDecision(STATIC_OBSTACLE_STOP, "input invalid/stale: odom="+std::to_string(odom_ok)+
                        " objects="+std::to_string(objects_ok)+" grid="+std::to_string(grid_ok)+" steering="+std::to_string(steering_ok));
        publishPredictionMarkers(-1, false);
    }
    else
        detectObstaclesInPredictedPath();

    visualization_msgs::Marker marker;
    marker.header.frame_id = "base_link";       // or "map", "odom", etc.
    marker.header.stamp    = ros::Time::now();
    marker.ns              = "ego_vehicle";
    marker.id              = 0;
    marker.type            = visualization_msgs::Marker::CUBE; // solid box
    marker.action          = visualization_msgs::Marker::ADD;

    // --- Box pose (center of your ego vehicle) ---
    marker.pose.position.x = WHEELBASE_LENGTH_ / 2.0;  // forward from base_link
    marker.pose.position.y = 0.0;
    marker.pose.position.z = 0.5;  // half of height so it sits on ground

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    // --- Box size (length, width, height in meters) ---
    marker.scale.x = VEHICLE_LENGTH_;   // length
    marker.scale.y = VEHICLE_WIDTH_;   // width
    marker.scale.z = 1;   // height

    // Stop red takes priority over replanning green. Expired activity must
    // not leave a green indication after the manager stops publishing.
    marker.color.a = 1.0f;
    if (this->collision_data_ == 0 || this->collision_data_ == 1)
    {
        marker.color.r = 1.0f;
    }
    else if ((this->collision_data_ == 7 || this->collision_data_ == 3) &&
             replan_active_ && fresh(replan_active_received_, ros::Time(0), 1.0))
    {
        marker.color.g = 1.0f;
    }
    else if (this->collision_data_ == 7)
    {
        marker.color.b = 1.0f; // Original clear-state blue.
    }
    else if (this->collision_data_ == 3)
    {
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
    }
    else
    {
        marker.color.r = marker.color.g = marker.color.b = 0.5f;
        marker.color.a = 0.3f;
    }

    // Optional: how long the marker stays if not updated
    marker.lifetime = ros::Duration(0); // 0 = forever (until deleted/overwritten)

    this->marker_pub_.publish(marker);
}

void CollisionDetector::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
{
    odom_flag_ = false;
    geometry_msgs::TransformStamped transform_stamped;
    try
    {
        // transform_stamped = tf_buffer.lookupTransform("world", "odom", ros::Time(0));
        transform_stamped = tf_buffer.lookupTransform(this->map_frame_, this->robot_frame_, ros::Time(0));
        // Read both axle positions at the SAME TF time, as rollout checking does.
        const auto rear=tf_buffer.lookupTransform(map_frame_,"base_link",transform_stamped.header.stamp);
        const preview::Point rear_point{rear.transform.translation.x,rear.transform.translation.y};
        const preview::Point front_point{transform_stamped.transform.translation.x,
                                         transform_stamped.transform.translation.y};
        preview::AxlePath measured(rear_point,front_point,WHEELBASE_LENGTH_);
        measured_rear_=rear_point;

    }
    catch (const std::exception& ex)
    {
        ROS_WARN("%s", ex.what());
        return;
    }
    // geometry_msgs::PoseStamped pose_before_transform, pose_after_transform;
    // pose_before_transform.header.frame_id = odom_msg->header.frame_id;
    // pose_before_transform.header.stamp = odom_msg->header.stamp;
    // pose_before_transform.pose = odom_msg->pose.pose;
    // tf2::doTransform(pose_before_transform, pose_after_transform, transform_stamped);
    tf::Quaternion q(transform_stamped.transform.rotation.x, transform_stamped.transform.rotation.y,
                    transform_stamped.transform.rotation.z, transform_stamped.transform.rotation.w);
    if (!std::isfinite(q.length2()) || q.length2() < 1e-12) return;
    q.normalize();
    tf::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, current_state_.yaw);

    // Current XY of robot (map frame)
    current_state_.x = transform_stamped.transform.translation.x;
    current_state_.y = transform_stamped.transform.translation.y;
    current_pose_z_ = transform_stamped.transform.translation.z;
    const auto& velocity = odom_msg->twist.twist.linear;
    current_state_.v = std::copysign(std::hypot(velocity.x, velocity.y), velocity.x);
    if (!std::isfinite(current_state_.x) || !std::isfinite(current_state_.y) ||
        !std::isfinite(current_state_.yaw) || !std::isfinite(current_state_.v) ||
        !std::isfinite(velocity.x) || !std::isfinite(velocity.y))
        return;
    odom_received_ = Clock::now();
    odom_stamp_ = odom_msg->header.stamp;
    pose_stamp_ = transform_stamped.header.stamp;
    odom_flag_ = true;
}

void CollisionDetector::encoderOdomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
{
    // current_state_.v = odom_msg->twist.twist.linear.x;
}

// zbl sbljq
void CollisionDetector::detectedObjectsCallback(
    const jsk_recognition_msgs::BoundingBoxArray::ConstPtr& detected_objects_msg)
{
    objects_valid_ = false;
    detected_objects_.clear();
    objects_received_ = Clock::now();
    objects_stamp_ = detected_objects_msg->header.stamp;
    std::vector<DetectedObject> converted;
    try
    {
        // The detector can fall back to the LiDAR frame when its TF lookup fails.
        // Convert every box explicitly; never interpret those coordinates as map.
        for (const auto& box : detected_objects_msg->boxes)
        {
            geometry_msgs::PoseStamped pose, mapped;
            pose.header = box.header;
            if (pose.header.frame_id.empty()) pose.header = detected_objects_msg->header;
            if (pose.header.frame_id.empty()) throw std::runtime_error("Obstacle frame is empty");
            while (!pose.header.frame_id.empty() && pose.header.frame_id.front() == '/')
                pose.header.frame_id.erase(0, 1);
            pose.pose = box.pose;
            const auto& q = pose.pose.orientation;
            const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
            if (!std::isfinite(norm) || norm < 1e-12 ||
                !std::isfinite(box.dimensions.x) || box.dimensions.x <= 0.0 ||
                !std::isfinite(box.dimensions.y) || box.dimensions.y <= 0.0 ||
                !std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y) ||
                !std::isfinite(pose.pose.position.z) ||
                !fresh(objects_received_, box.header.stamp, obstacles_timeout_))
                throw std::runtime_error("Invalid/stale obstacle box");
            if (pose.header.frame_id == map_frame_) mapped = pose;
            else
            {
                const auto transform = tf_buffer.lookupTransform(map_frame_, pose.header.frame_id, ros::Time(0));
                if (!fresh(objects_received_, transform.header.stamp, tf_timeout_))
                    throw std::runtime_error("Obstacle transform is stale");
                tf2::doTransform(pose, mapped, transform);
            }
            tf::Quaternion rotation;
            tf::quaternionMsgToTF(mapped.pose.orientation, rotation);
            rotation.normalize();
            const double yaw = tf::getYaw(rotation);
            if (!std::isfinite(mapped.pose.position.x) || !std::isfinite(mapped.pose.position.y) ||
                !std::isfinite(yaw)) throw std::runtime_error("Invalid transformed obstacle");
            DetectedObject object;
            object.velocity = {0.0, 0.0};  // BoundingBoxArray has no measured velocity.
            const double dx = box.dimensions.x / 2.0, dy = box.dimensions.y / 2.0;
            for (const auto& corner : std::vector<std::pair<double, double>>{
                     {dx, dy}, {dx, -dy}, {-dx, -dy}, {-dx, dy}})
            {
                Waypoint point{};
                point.x = mapped.pose.position.x + corner.first*std::cos(yaw) - corner.second*std::sin(yaw);
                point.y = mapped.pose.position.y + corner.first*std::sin(yaw) + corner.second*std::cos(yaw);
                object.convex_hull.points.push_back(point);
            }
            object.convex_hull.points.push_back(object.convex_hull.points.front());
            converted.push_back(object);
        }
    }
    catch (const std::exception& ex)
    {
        ROS_WARN_THROTTLE(2.0, "Invalid obstacle input: %s", ex.what());
        return;
    }
    detected_objects_.swap(converted);
    objects_valid_ = true; // A fresh empty array is a valid clear scene.
}


void CollisionDetector::gridHealthCallback(const std_msgs::Bool::ConstPtr& msg)
{
    grid_health_=msg->data;
}

void CollisionDetector::layersCallback(const karcher_local_planner::ObstacleGridLayers::ConstPtr& msg)
{
    grid_valid_=false;
    try {
        boundary_.assign(*msg,max_grid_cells_,grid_threshold_);
        nav_msgs::OccupancyGrid::ConstPtr combined(new nav_msgs::OccupancyGrid(msg->grid));
        gridCallback(combined);
    } catch (const std::exception& ex) {
        boundary_.invalidate(); ROS_WARN_THROTTLE(2,"Collision boundary grid: %s",ex.what());
    }
}

void CollisionDetector::gridCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
    grid_valid_=false; blocking_cell_valid_=false;
    try
    {
        if (msg->header.stamp.isZero()) throw std::runtime_error("grid stamp is zero");
        geometry_msgs::PoseStamped origin;
        origin.header=msg->header;
        origin.header.frame_id=preview::frame(origin.header.frame_id);
        origin.pose=msg->info.origin;
        if (origin.header.frame_id.empty() || !std::isfinite(origin.pose.position.z))
            throw std::runtime_error("invalid grid origin/frame");
        preview::yaw(origin.pose.orientation); // Validate quaternion before tf2 normalization.
        if (origin.header.frame_id!=map_frame_)
        {
            const auto t=tf_buffer.lookupTransform(map_frame_,origin.header.frame_id,
                                                   origin.header.stamp,ros::Duration(0.05));
            geometry_msgs::PoseStamped mapped;
            tf2::doTransform(origin,mapped,t); origin=mapped;
        }
        preview::yaw(origin.pose.orientation);
        tf2::Quaternion q; tf2::fromMsg(origin.pose.orientation,q); q.normalize();
        double roll,pitch,heading; tf2::Matrix3x3(q).getRPY(roll,pitch,heading);
        if (!std::isfinite(roll) || !std::isfinite(pitch) ||
            std::abs(roll)>0.001 || std::abs(pitch)>0.001)
            throw std::runtime_error("grid plane is tilted");
        grid_map_.assign(msg,{{origin.pose.position.x,origin.pose.position.y},heading},
                         max_grid_cells_,grid_threshold_);
        grid_=msg; grid_valid_=true;
    }
    catch (const std::exception& ex) { ROS_WARN_THROTTLE(2,"Collision grid: %s",ex.what()); }
}

void CollisionDetector::cmdVelOutCallback(const geometry_msgs::Twist::ConstPtr& cmd_vel_out_msg)
{
    if (!std::isfinite(cmd_vel_out_msg->angular.z))
    {
        steering_received_ = Clock::time_point{};
        return;
    }
    current_steering_angle_ = cmd_vel_out_msg->angular.z / 180.0 * M_PI;
    steering_received_ = Clock::now();
}

void CollisionDetector::detectObstaclesInPredictedPath()
{
    blocking_cell_valid_=false;
    grid_cell_checks_=0;
    // Keep the existing low-speed envelope, but scale only its growth above
    // the configured speed floor. No historical encounter speed is retained.
    const double timing_speed = std::abs(current_state_.v);
    const double distance_speed = SPEED_THRESHOLD_ + speed_distance_gain_ *
        std::max(0.0,timing_speed-SPEED_THRESHOLD_);
    const double stop_distance = distance_speed * COLLISION_TIME_THRESHOLD_ + front_stop_buffer_;
    const double horizon = std::max(min_preview_distance_,
                                   distance_speed * LOOKAHEAD_TIME_ + front_stop_buffer_);
    // Hysteresis is bounded by the current envelope: it cannot lengthen the
    // bumper using a contact distance measured at an earlier, higher speed.
    const double release_distance = std::min(horizon,stop_distance+stop_release_margin_);
    predicted_path_.clear();
    predicted_distances_.clear();
    Waypoint current{};
    current.x = current_state_.x;
    current.y = current_state_.y;
    current.heading = current_state_.yaw;
    predicted_path_.push_back(current);
    predicted_distances_.push_back(0.0);
    if (follow_tracker_path_)
    {
        bool route_ready=false;
        std::string route_error="selected route invalid/unavailable";
        try { route_ready=buildPathPrediction(horizon); }
        catch (const std::exception& ex) {
            route_error=std::string("forward route connection: ")+ex.what();
        }
        if (!route_ready)
        {
            ROS_WARN_THROTTLE(2.0,"Collision prediction: %s",route_error.c_str());
            clearing_ = false;
            publishDecision(STATIC_OBSTACLE_STOP,route_error,-1,
                            stop_distance,horizon,timing_speed);
            publishPredictionMarkers(-1, false);
            return;
        }
    }
    else if (!buildSteeringPrediction(horizon))
    {
        ROS_WARN_THROTTLE(2.0, "Steering prediction exceeds its sampling limit; stopping");
        clearing_ = false;
        publishDecision(STATIC_OBSTACLE_STOP,"steering prediction sampling limit",-1,
                        stop_distance,horizon,timing_speed);
        publishPredictionMarkers(-1, false);
        return;
    }

    // A route's tangent is the front axle's travel direction, not body yaw.
    // Use the same paired-axle swept body geometry as the rollout checker.
    try {
        if (follow_tracker_path_) buildAxlePrediction();
        else {
            // The steering-model fallback already supplies physical body yaw.
            // Anchor its current footprint to the same measured axle pair.
            preview::AxlePath measured(measured_rear_,{current.x,current.y},WHEELBASE_LENGTH_);
            predicted_path_.front().heading=measured.pose().heading;
        }
    } catch (const std::exception& ex) {
        clearing_=false;
        publishDecision(STATIC_OBSTACLE_STOP,std::string("paired-axle prediction: ")+ex.what(),-1,
                        stop_distance,horizon,timing_speed);
        publishPredictionMarkers(-1,false);
        return;
    }
    base_link_state_ = getRearFromFrontAxle(current_state_, WHEELBASE_LENGTH_);
    base_link_state_.x=measured_rear_.x; base_link_state_.y=measured_rear_.y;
    base_link_state_.yaw=predicted_path_.front().heading;
    publishPredictedTrajectoryAsPolygon(predicted_path_, VEHICLE_WIDTH_, LATERAL_SAFETY_MARGIN_, visualization_z_+bumper_height_offset_);
    int first_collision = -1;
    int first_boundary = -1;
    bool boundary_near=false;
    preview::GridPolygon boundary_contact{};
    int state = TRANSIT;
    try
    {
        for (size_t i=0; i<predicted_path_.size(); ++i)
        {
            const Polygon vehicle=footprint(predicted_path_[i]);
            bool collision=false;
            if (use_grid_)
            {
                preview::GridPolygon body;
                for (unsigned j=0; j<4; ++j) body[j]={vehicle.points[j].x,vehicle.points[j].y};
                preview::GridPolygon boundary_cell;
                const int road=boundary_.check(body,boundary_cell,grid_cell_checks_,
                                               max_grid_cell_checks_,grid_threshold_);
                if (road==2) throw std::runtime_error("predicted footprint outside road boundary grid");
                if (road==1) {
                    if (first_boundary<0) {
                        first_boundary=static_cast<int>(i); boundary_contact=boundary_cell;
                    }
                    const double distance=predicted_distances_[i];
                    if (distance<=stop_distance || (stop_latched_ && distance<=release_distance))
                        boundary_near=true;
                }
                // Keep checking road edges after the first ordinary obstacle:
                // otherwise holding A at that obstacle could hide a later edge.
                if (first_collision>=0) continue;
                const int result=grid_map_.check(body,blocking_cell_,grid_cell_checks_,
                    max_grid_cell_checks_,grid_threshold_,grid_unknown_is_obstacle_);
                if (result==2) throw std::runtime_error("predicted footprint outside obstacle grid");
                collision=result==1;
                blocking_cell_valid_=collision;
            }
            if (use_boxes_ && !collision)
                for (const auto& object:detected_objects_)
                    if (Polygon::polygonsIntersect(vehicle,object.convex_hull)) { collision=true; break; }
            if (!collision) continue;
            first_collision=static_cast<int>(i);
            const double distance=predicted_distances_[i];
            const bool near=distance<=stop_distance || (stop_latched_ && distance<=release_distance);
            state=near ? STATIC_OBSTACLE_STOP : OBSTACLE_SLOWDOWN;
            if (!boundary_.enabled()) break;
        }
        if (boundary_near) {
            state=STATIC_OBSTACLE_STOP;
            first_collision=first_boundary;
            blocking_cell_=boundary_contact; blocking_cell_valid_=true;
            boundary_stop_latched_=true;
        }
    }
    catch (const std::exception& ex)
    {
        clearing_=false; blocking_cell_valid_=false;
        publishDecision(STATIC_OBSTACLE_STOP,ex.what(),-1,stop_distance,horizon,timing_speed);
        publishPredictionMarkers(-1,false);
        return;
    }
    if (state == STATIC_OBSTACLE_STOP)
    {
        stop_latched_ = true;
        clearing_ = false;
    }
    else if (stop_latched_)
    {
        if (!clearing_) { clear_since_ = Clock::now(); clearing_ = true; }
        if (std::chrono::duration<double>(Clock::now()-clear_since_).count() < clear_hold_time_)
            state = STATIC_OBSTACLE_STOP;
        else
        {
            stop_latched_ = false;
            boundary_stop_latched_ = false;
            clearing_ = false;
        }
    }
    const bool boundary_stop=state==STATIC_OBSTACLE_STOP && boundary_stop_latched_;
    const std::string reason = boundary_stop ?
        (clearing_ ? "road boundary; waiting for stable clear region" : "road boundary") :
        state==STATIC_OBSTACLE_STOP ?
        (clearing_ ? "holding stop; waiting for stable clear region" : "obstacle in stop region") :
        (state==OBSTACLE_SLOWDOWN ? "obstacle beyond stop region" : "clear");
    publishDecision(state,reason,first_collision>=0 ? predicted_distances_[first_collision] : -1,
                    stop_distance,horizon,timing_speed,true);
    // A valid road-boundary contact is now an overridable obstacle stop.
    // Input/TF/route/prediction failures still publish healthy=false above.
    publishPredictionMarkers(first_collision, true);
}

void CollisionDetector::publishDecision(int state, const std::string& reason,
    double contact, double stop_distance, double horizon, double prediction_speed, bool healthy)
{
    const int base_state=state;
    const double dt_age=dt_collision_received_==Clock::time_point{} ? -1.0 :
        std::chrono::duration<double>(Clock::now()-dt_collision_received_).count();
    const bool dt_fresh=dt_age>=0.0 && dt_age<=dt_collision_timeout_;
    const bool dt_valid=dt_collision_enabled_ && dt_fresh &&
        dt_collision_state_>=0 && dt_collision_state_<=3;
    const char* dt_status=!dt_collision_enabled_ ? "disabled" : dt_age<0 ? "missing" :
        !dt_fresh ? "timeout" : dt_collision_state_==-1 ? "unavailable" :
        !dt_valid ? "invalid_state" : "valid";
    std::string fused_reason=reason;
    // A DT clear/unavailable result must NEVER clear a base obstacle/fault stop.
    // Only a healthy slow/clear base decision can be made more restrictive.
    // Keep DT stops separate from the base spatial stop/release latch.
    if (healthy && dt_valid && (state==TRANSIT || state==OBSTACLE_SLOWDOWN))
    {
        if (dt_collision_state_==3)
        {
            state=DYNAMIC_OBSTACLE_STOP;
            fused_reason="DT predicted collision flag=3 (stop); base_reason="+reason;
        }
        else if (dt_collision_state_==1 || dt_collision_state_==2)
        {
            state=OBSTACLE_SLOWDOWN;
            fused_reason="DT predicted collision flag="+std::to_string(dt_collision_state_)+
                " (slow); base_reason="+reason;
        }
    }
    if (dt_collision_enabled_ && !dt_valid)
        fused_reason+="; DT "+std::string(dt_status)+", using base collision check";
    karcher_local_planner::CollisionStatus safety;
    safety.header.stamp=ros::Time::now(); safety.header.seq=++decision_sequence_;
    safety.state=state; safety.healthy=healthy;
    safety.obstacle_stop=healthy && (state==DYNAMIC_OBSTACLE_STOP || state==STATIC_OBSTACLE_STOP);
    last_decision_reason_=fused_reason;
    safety.reason=fused_reason; safety_status_pub_.publish(safety);
    publishState(state);
    std::ostringstream text;
    text<<"state="<<state<<"; reason="<<fused_reason
        <<"; base_state="<<base_state<<"; base_reason="<<reason
        <<"; dt_enabled="<<dt_collision_enabled_<<"; dt_state="<<dt_collision_state_
        <<"; dt_status="<<dt_status<<"; dt_fresh="<<dt_fresh
        <<"; dt_age_s="<<dt_age<<"; dt_timeout_s="<<dt_collision_timeout_
        <<"; dt_changed_state="<<(state!=base_state)
        <<"; contact_distance_m="<<contact
        <<"; stop_threshold_m="<<stop_distance<<"; prediction_speed_mps="<<prediction_speed
        <<"; lookahead_m="<<horizon<<"; speed_distance_gain="<<speed_distance_gain_
        <<"; speed_floor_mps="<<SPEED_THRESHOLD_<<"; stop_latched="<<stop_latched_
        <<"; release_threshold_m="<<(stop_distance>=0 ?
            std::min(horizon,stop_distance+stop_release_margin_) : -1)
        <<"; clearing="<<clearing_<<"; clear_seconds="
        <<(clearing_ ? std::chrono::duration<double>(Clock::now()-clear_since_).count() : 0.0)
        <<"; clear_required_s="<<clear_hold_time_<<"; release_margin_m="<<stop_release_margin_
        <<"; footprint_model="<<(follow_tracker_path_ ? "paired_axle" : "steering_model")
        <<"; route_connection="<<(follow_tracker_path_ ? "forward_join" : "steering_model")
        <<"; front_join_distance_m="<<front_join_distance_
        <<"; front_join_search_distance_m="<<front_join_search_distance_
        <<"; obstacle_source="<<obstacle_source_
        <<"; obstacle_count="<<detected_objects_.size()
        <<"; occupied_cells="<<grid_map_.occupiedCount()<<"; grid_cell_checks="<<grid_cell_checks_
        <<"; grid_valid="<<grid_valid_<<"; grid_health="<<grid_health_
        <<"; road_boundary_enabled="<<boundary_.enabled()
        <<"; boundary_cells="<<boundary_.occupiedCount()
        <<"; boundary_stop="<<boundary_stop_latched_
        <<"; grid_freshness_check=disabled"
        <<"; grid_age_s="<<(grid_ ? (ros::Time::now()-grid_->header.stamp).toSec() : -1);
    if (blocking_cell_valid_)
        text<<"; blocking_cell_map_x="<<(blocking_cell_[0].x+blocking_cell_[2].x)/2
            <<"; blocking_cell_map_y="<<(blocking_cell_[0].y+blocking_cell_[2].y)/2;
    std_msgs::String message; message.data=text.str(); decision_status_pub_.publish(message);
}

void CollisionDetector::projectDynamicObstaclePath(const BoxObstacle& dynamic_obstacle)
{
    VehicleState predicted_state;
    predicted_state.x = dynamic_obstacle.x;
    predicted_state.y = dynamic_obstacle.y;
    predicted_state.yaw = dynamic_obstacle.heading;
    predicted_state.v = sqrt(pow(dynamic_obstacle.vx, 2) + pow(dynamic_obstacle.vy, 2));

    dynamic_obstacle_path_.clear();

    for(double t = 0; t <= LOOKAHEAD_TIME_; t += DELTA_T_)
    {
        VehicleState next_state;

        next_state.x = predicted_state.x + DELTA_T_ * dynamic_obstacle.vx;
        next_state.y = predicted_state.y + DELTA_T_ * dynamic_obstacle.vy;
        next_state.yaw = 0;

        Waypoint wp;
        wp.x = next_state.x;
        wp.y = next_state.y;
        wp.heading = next_state.yaw;

        dynamic_obstacle_path_.push_back(wp);

        predicted_state = next_state;
    }

    publishDynamicObstaclePath();
}

void CollisionDetector::publishDynamicObstaclePath()
{
    nav_msgs::Path dynamic_obstacle_path_msg;

    // dynamic_obstacle_path_msg.header.frame_id = "world";
    dynamic_obstacle_path_msg.header.frame_id = "map";


    for (int i = 0; i < dynamic_obstacle_path_.size(); i++)
    {
        geometry_msgs::PoseStamped pose;
        // pose.header.frame_id = "world";
        pose.header.frame_id = "map";
        pose.pose.position.x = dynamic_obstacle_path_[i].x;
        pose.pose.position.y = dynamic_obstacle_path_[i].y;
        geometry_msgs::Quaternion pose_quat = tf::createQuaternionMsgFromYaw(dynamic_obstacle_path_[i].heading);
        pose.pose.orientation = pose_quat;

        dynamic_obstacle_path_msg.poses.emplace_back(pose);
    }

    dynamic_obstacle_path_pub_.publish(dynamic_obstacle_path_msg);
}

VehicleState CollisionDetector::getLinkPosition(const VehicleState& state, const double& link_length)
{
    VehicleState new_state;

    new_state.x = state.x + cos(state.yaw) * link_length;
    new_state.y = state.y + sin(state.yaw) * link_length;
    new_state.yaw = state.yaw;
    new_state.v = state.v;

    return new_state;
}

VehicleState CollisionDetector::getFrontAxleFromBaselink(const VehicleState& baselink_state, const double& L)
{
    return getLinkPosition(baselink_state, L);
}

VehicleState CollisionDetector::getRearFromFrontAxle(const VehicleState& front_link_state, const double& L)
{
    return getLinkPosition(front_link_state, -L);
}

VehicleState CollisionDetector::getCOGFromBaselink(const VehicleState& baselink_state, const double& Lr)
{
    return getLinkPosition(baselink_state, Lr);
}

void CollisionDetector::projectFuturePath(const VehicleState& state, std::vector<Waypoint>& predicted_path)
{
    VehicleState predicted_state = state;
    predicted_state.v = fmax(state.v, SPEED_THRESHOLD_);
    // ActuatorState actuator(steering_angle, 0);

    predicted_path_.clear();

    for(double t = 0; t <= LOOKAHEAD_TIME_; t += DELTA_T_)
    {
        VehicleState next_state = getNextKinematicModelState(predicted_state);

        Waypoint wp;
        wp.x = next_state.x;
        wp.y = next_state.y;
        wp.heading = next_state.yaw;

        predicted_path_.push_back(wp);

        predicted_state = next_state;
    }
}

// Get the next state vector of the kinematic bicycle model
VehicleState CollisionDetector::getNextKinematicModelState(const VehicleState& state)
{
    // Create a new vector for the next state.
    VehicleState next_state;

    // state vector [x, y, psi, v]
    double x = state.x;
    double y = state.y;
    double psi = state.yaw;
    double v = state.v;

    // actuators inputs [delta, a]
    // double delta = actuator.delta;
    // double a = actuator.a;
    // double delta = current_state_.steer;
    double delta = current_steering_angle_;
    double a = 0;

    /** Equations for the bicycle vehicle kinematic model:
     * x_[t+1] = x[t] + v[t] * cos(psi[t]) * DELTA_T
     * y_[t+1] = y[t] + v[t] * sin(psi[t]) * DELTA_T
     * psi_[t+1] = psi[t] + v[t] / Lf * delta[t] * DELTA_T
     * v_[t+1] = v[t] + a[t] * DELTA_T
     */
    next_state.x = x + v * cos(psi) * DELTA_T_;
    next_state.y = y + v * sin(psi) * DELTA_T_;
    next_state.yaw = psi + v / (WHEELBASE_LENGTH_) * tan(delta) * DELTA_T_;
    next_state.v = v + a * DELTA_T_;

    return next_state;
}

// TODO: for detected objects
bool CollisionDetector::checkForCollision(const Waypoint& predicted_state, const Polygon& obstacle, const double& vehicle_width, 
                                            const double& vehicle_length, const double& wheelbase_length, const double& safety_margin)
{
    Mat3 rotationMat(predicted_state.heading - M_PI_2);
    Mat3 translationMat(predicted_state.x, predicted_state.y);

    double critical_lateral_distance = (VEHICLE_WIDTH_)/2.0 + LATERAL_SAFETY_MARGIN_;
    // double critical_long_front_distance = WHEELBASE_LENGTH_/2.0 + VEHICLE_LENGTH_/2.0 + SAFETY_MARGIN_;
    double critical_long_front_distance = (VEHICLE_LENGTH_ - WHEELBASE_LENGTH_)/2.0 + 2*SAFETY_MARGIN_;
    double critical_long_back_distance = (VEHICLE_LENGTH_ + WHEELBASE_LENGTH_)/2.0 + BACK_SAFETY_MARGIN_;

    Waypoint bottom_left;
    bottom_left.x = -critical_lateral_distance;
    bottom_left.y = -critical_long_back_distance;

    Waypoint bottom_right;
    bottom_right.x = critical_lateral_distance;
    bottom_right.y = -critical_long_back_distance;

    Waypoint top_right;
    top_right.x = critical_lateral_distance;
    top_right.y = critical_long_front_distance;

    Waypoint top_left;
    top_left.x = -critical_lateral_distance;
    top_left.y = critical_long_front_distance;

    bottom_left = rotationMat*bottom_left;
    bottom_left = translationMat*bottom_left;

    top_right = rotationMat*top_right;
    top_right = translationMat*top_right;

    bottom_right = rotationMat*bottom_right;
    bottom_right = translationMat*bottom_right;

    top_left = rotationMat*top_left;
    top_left = translationMat*top_left;

    Polygon safety_box;
    safety_box.points.push_back(bottom_left);
    safety_box.points.push_back(bottom_right);
    safety_box.points.push_back(top_right);
    safety_box.points.push_back(top_left);
    safety_box.points.push_back(bottom_left);

    if (Polygon::polygonsIntersect(safety_box, obstacle)) return true; // collision 

    return false;
}

void CollisionDetector::publishPredictedTrajectoryAsPolygon(const std::vector<Waypoint>& path, double vehicle_width,
                                                            double safety_margin, double height)
{
    geometry_msgs::PolygonStamped polygon_msg;
    polygon_msg.header.frame_id = "map";
    polygon_msg.header.stamp = ros::Time::now();


    std::vector<geometry_msgs::Point32> left_bound;
    std::vector<geometry_msgs::Point32> right_bound;
    std::vector<geometry_msgs::Point32> left_right_points;

    // baselink position
    left_right_points =
        getBothSidesPoints(base_link_state_.x, base_link_state_.y, base_link_state_.yaw, vehicle_width/2, safety_margin, height);
    left_bound.push_back(left_right_points.at(0));
    right_bound.push_back(left_right_points.at(1));

    // front_link position
    left_right_points =
        getBothSidesPoints(current_state_.x, current_state_.y, path.empty() ? current_state_.yaw : path.front().heading, vehicle_width/2, safety_margin, height);
    left_bound.push_back(left_right_points.at(0));
    right_bound.push_back(left_right_points.at(1));

    // Find the rest of the projected trajectory from front axle
    for(int i = 0; i < path.size(); i++)
    {
        left_right_points =
            getBothSidesPoints(path.at(i).x, path.at(i).y, path.at(i).heading, vehicle_width/2, safety_margin, height);
        left_bound.push_back(left_right_points.at(0));
        right_bound.push_back(left_right_points.at(1));
    }

    for(int i = 0; i < left_bound.size(); i++)
    {
        polygon_msg.polygon.points.emplace_back(left_bound.at(i));
    }
    for(int i = right_bound.size(); i > 0; i--)
    {
        polygon_msg.polygon.points.emplace_back(right_bound.at(i - 1));
    }

    virtual_bumper_outline_=polygon_msg.polygon;
    virtual_bumper_rviz_pub_.publish(polygon_msg);
}

std::vector<geometry_msgs::Point32> CollisionDetector::getBothSidesPoints(double x, double y, double yaw, double width,
                                                                          double margin, double height)
{
    geometry_msgs::Point32 left_point, right_point;

    // left being positive
    double left_direction = yaw + M_PI_2;

    left_point.x = x + cos(left_direction) * (width + margin);
    left_point.y = y + sin(left_direction) * (width + margin);
    left_point.z = height;

    right_point.x = x - cos(left_direction) * (width + margin);
    right_point.y = y - sin(left_direction) * (width + margin);
    right_point.z = height;

    return { left_point, right_point };
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "collision_detector");
    try
    {
        CollisionDetector collision_detector_obj;
        ros::spin();
    }
    catch (const std::exception& ex)
    {
        ROS_FATAL("Collision detector failed to start: %s", ex.what());
        return 1;
    }
    return 0;
}

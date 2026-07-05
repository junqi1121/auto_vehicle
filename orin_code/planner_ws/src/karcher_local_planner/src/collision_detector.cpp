#include "karcher_local_planner/collision_detector.h"

// Constructor
CollisionDetector::CollisionDetector() : tf_listener(tf_buffer)
{
    ros::NodeHandle private_nh("~");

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
    ROS_ASSERT(private_nh.getParam("odom_topic", odom_topic_));
    ROS_ASSERT(private_nh.getParam("encoder_odom_topic", encoder_odom_topic_));
    // ROS_ASSERT(private_nh.getParam("obstacles_topic", obstacles_topic_));
    ROS_ASSERT(private_nh.getParam("detected_objects_topic", detected_objects_topic_));
    ROS_ASSERT(private_nh.getParam("cmd_vel_out_topic", cmd_vel_out_topic_));

    ROS_ASSERT(private_nh.getParam("collision_data", collision_data_topic_));
    ROS_ASSERT(private_nh.getParam("virtual_bumper_rviz_topic", virtual_bumper_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("dynamic_obstacle_path_topic", dynamic_obstacle_path_topic_));

    // Planning Frequency
    ROS_ASSERT(private_nh.getParam("planning_frequency", planning_frequency_));

    // Time Settings
    ROS_ASSERT(private_nh.getParam("lookahead_time", LOOKAHEAD_TIME_));
    ROS_ASSERT(private_nh.getParam("delta_t", DELTA_T_));

    // Thresholds
    ROS_ASSERT(private_nh.getParam("speed_threshold", SPEED_THRESHOLD_));
    ROS_ASSERT(private_nh.getParam("dynamic_obstacle_speed", DYNAMIC_OBSTACLE_SPEED_));
    ROS_ASSERT(private_nh.getParam("collision_time_threshold", COLLISION_TIME_THRESHOLD_));
    ROS_ASSERT(private_nh.getParam("safety_margin", SAFETY_MARGIN_));
    ROS_ASSERT(private_nh.getParam("back_safety_margin", BACK_SAFETY_MARGIN_));
    
    // Vehicle Dimensions
    ROS_ASSERT(private_nh.getParam("vehicle_width", VEHICLE_WIDTH_));
    ROS_ASSERT(private_nh.getParam("vehicle_length", VEHICLE_LENGTH_));
    ROS_ASSERT(private_nh.getParam("wheelbase_length", WHEELBASE_LENGTH_));
    
    /******************** Subscribe and Advertise ********************/
    // Subscribe
    odom_sub_ = nh.subscribe(odom_topic_, 1, &CollisionDetector::odomCallback, this);
    encoder_odom_sub_ = nh.subscribe(encoder_odom_topic_, 1, &CollisionDetector::encoderOdomCallback, this);
    // obstacles_sub_ = nh.subscribe(obstacles_topic_, 1, &CollisionDetector::obstaclesCallback, this);
    detected_objects_sub_ = nh.subscribe(detected_objects_topic_, 1, &CollisionDetector::detectedObjectsCallback, this);
    cmd_vel_out_sub_ = nh.subscribe(cmd_vel_out_topic_, 1, &CollisionDetector::cmdVelOutCallback, this);

    // Advertise
    collision_data_pub_ = nh.advertise<std_msgs::Int16>(collision_data_topic_, 1);
    virtual_bumper_rviz_pub_ = nh.advertise<geometry_msgs::PolygonStamped>(virtual_bumper_rviz_topic_, 1);
    dynamic_obstacle_path_pub_ = nh.advertise<nav_msgs::Path>(dynamic_obstacle_path_topic_, 1);
    marker_pub_ = nh.advertise<visualization_msgs::Marker>("/ego_box", 1);
    // Timer
    timer = nh.createTimer(ros::Duration(1.0 / planning_frequency_), &CollisionDetector::mainTimerCallback, this);

    /******************** Initialize Class Variables ********************/ 
    odom_flag_ = false;

    map_frame_ = "map";
    robot_frame_ = "front_link";
 
    current_steering_angle_ = 0;

    ROS_INFO("Collision Detector: Ready.");
};

void CollisionDetector::mainTimerCallback(const ros::TimerEvent& timer_event)
{
    if(!odom_flag_)
    {
        ROS_WARN("Collision Detector: Odom data not received!");
        return;
    }
    // if(obstacles_.empty())
    // {
    //     ROS_WARN("Collision Detector: No Obstacles!");
    //     return;
    // }
    if(detected_objects_.empty())
    {
        ROS_WARN("Collision Detector: No Detected Objects!");
        return;
    }

    detectObstaclesInPredictedPath();

    visualization_msgs::Marker marker;
    marker.header.frame_id = "base_link";       // or "map", "odom", etc.
    marker.header.stamp    = ros::Time::now();
    marker.ns              = "ego_vehicle";
    marker.id              = 0;
    marker.type            = visualization_msgs::Marker::CUBE; // solid box
    marker.action          = visualization_msgs::Marker::ADD;

    // --- Box pose (center of your ego vehicle) ---
    marker.pose.position.x = 1.45;  // forward from base_link
    marker.pose.position.y = 0.0;
    marker.pose.position.z = 0.5;  // half of height so it sits on ground

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    // --- Box size (length, width, height in meters) ---
    marker.scale.x = 3.2;   // length
    marker.scale.y = 1.4;   // width
    marker.scale.z = 1;   // height

    // --- Color (RGBA, 0.0–1.0) ---
    if (this->collision_data_ == 7)
    {
        // GREEN — safe
        marker.color.r = 0.0f;
        marker.color.g = 0.0f;
        marker.color.b = 1.0f;
        marker.color.a = 1.0f;
    }
    else if (this->collision_data_ == 0 || this->collision_data_ == 1)
    {
        // RED — danger
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;   // make red more visible
    }
    else if (this->collision_data_ == 3)
    {
        // YELLOW — warning
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;
    }
    else
    {
        // DEFAULT — light gray
        marker.color.r = 0.5f;
        marker.color.g = 0.5f;
        marker.color.b = 0.5f;
        marker.color.a = 0.3f;
    }
    
  


    // Optional: how long the marker stays if not updated
    marker.lifetime = ros::Duration(0); // 0 = forever (until deleted/overwritten)

    this->marker_pub_.publish(marker);
    this->collision_data_ = 7;
}

void CollisionDetector::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
{
    geometry_msgs::TransformStamped transform_stamped;
    try
    {
        // transform_stamped = tf_buffer.lookupTransform("world", "odom", ros::Time(0));
        transform_stamped = tf_buffer.lookupTransform(this->map_frame_, this->robot_frame_, ros::Time(0));

    }
    catch (tf2::TransformException& ex)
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
    tf::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, current_state_.yaw);

    // Current XY of robot (map frame)
    current_state_.x = transform_stamped.transform.translation.x;
    current_state_.y = transform_stamped.transform.translation.y;
    current_state_.v = odom_msg->twist.twist.linear.x;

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
    detected_objects_.clear();

    // 对每一个 BoundingBox 生成一个 DetectedObject（带凸包）
    for (size_t i = 0; i < detected_objects_msg->boxes.size(); ++i)
    {
        const auto& box = detected_objects_msg->boxes[i];

        // 1. 先做一个距离过滤（和原来一样，基于中心与长度）
        Waypoint obj_center;
        obj_center.x = box.pose.position.x;
        obj_center.y = box.pose.position.y;

        double obj_length = std::max(box.dimensions.x, box.dimensions.y);
        double dist_to_obj_center = distance2points(current_state_, obj_center);
        if (dist_to_obj_center - obj_length - VEHICLE_LENGTH_ > 20.0)
        {
            continue;
        }

        DetectedObject object;

        // 2. BoundingBox 没有速度信息，这里先默认 0（或者以后你可以从 tracker 加进去）
        object.velocity.clear();
        object.velocity.push_back(0.0);  // vx
        object.velocity.push_back(0.0);  // vy

        // 3. 从 BoundingBox 构造一个 4 点的凸包（朝向按 pose.orientation 的 yaw）
        double cx = box.pose.position.x;
        double cy = box.pose.position.y;

        double roll, pitch, yaw;
        {
            tf::Quaternion q(box.pose.orientation.x,
                             box.pose.orientation.y,
                             box.pose.orientation.z,
                             box.pose.orientation.w);
            tf::Matrix3x3 m(q);
            m.getRPY(roll, pitch, yaw);
        }

        double dx = box.dimensions.x * 0.5;
        double dy = box.dimensions.y * 0.5;

        // 以 bbox 中心为原点的本地坐标系中的四个角
        std::vector<std::pair<double, double>> corners_local = {
            { dx,  dy},
            { dx, -dy},
            {-dx, -dy},
            {-dx,  dy}
        };

        for (const auto& c : corners_local)
        {
            double lx = c.first;
            double ly = c.second;

            Waypoint p;
            p.x = cx + lx * std::cos(yaw) - ly * std::sin(yaw);
            p.y = cy + lx * std::sin(yaw) + ly * std::cos(yaw);
            object.convex_hull.points.push_back(p);
        }

        // 闭合多边形（首尾一致）
        if (!object.convex_hull.points.empty())
        {
            object.convex_hull.points.push_back(object.convex_hull.points.front());
        }

        detected_objects_.push_back(object);
    }
}


void CollisionDetector::cmdVelOutCallback(const geometry_msgs::Twist::ConstPtr& cmd_vel_out_msg)
{
    current_steering_angle_ = cmd_vel_out_msg->angular.z / 180 * M_PI;
    ROS_INFO("current_steering_angle_: %f", current_steering_angle_);
}

void CollisionDetector::detectObstaclesInPredictedPath()
{
    std_msgs::Int16 collision_detector_msg;

    collision_detector_msg.data = TRANSIT;

    // frontaxle_state_ = getFrontAxleFromBaselink(current_state_, WHEELBASE_LENGTH_);
    // COG_state_ = getCOGFromBaselink(current_state_, WHEELBASE_LENGTH_/2);
    this->base_link_state_ = getRearFromFrontAxle(current_state_, WHEELBASE_LENGTH_);

    // projectFuturePath(frontaxle_state_, predicted_path_);
    projectFuturePath(current_state_, predicted_path_);
    publishPredictedTrajectoryAsPolygon(predicted_path_, VEHICLE_WIDTH_, SAFETY_MARGIN_, 0.0);

    bool collision_flag;

    // TODO: this is for detected objects
    for(int t = 0; t <= int(LOOKAHEAD_TIME_ / DELTA_T_); t++)
    {
        for(int i = 0; i < detected_objects_.size(); i++)
        {
            double obs_speed = sqrt(pow(detected_objects_[i].velocity[0], 2) + pow(detected_objects_[i].velocity[1], 2));

            collision_flag = checkForCollision(predicted_path_[t], detected_objects_[i].convex_hull, VEHICLE_WIDTH_, VEHICLE_LENGTH_, WHEELBASE_LENGTH_, SAFETY_MARGIN_);
            // ROS_WARN("collision flag: %d",collision_flag);
            if(t <= COLLISION_TIME_THRESHOLD_ && collision_flag)
            {
                if(obs_speed >= DYNAMIC_OBSTACLE_SPEED_)
                {
                    collision_detector_msg.data = DYNAMIC_OBSTACLE_STOP;
                    this->collision_data_ = DYNAMIC_OBSTACLE_STOP;
                }
                else
                {
                    collision_detector_msg.data = STATIC_OBSTACLE_STOP;
                    this->collision_data_ = STATIC_OBSTACLE_STOP;
                }
                ROS_WARN("Time to collision: %f", t * DELTA_T_);
                collision_data_pub_.publish(collision_detector_msg);
                return;
            }
            else if(t > COLLISION_TIME_THRESHOLD_ && collision_flag)
            {
                collision_detector_msg.data = OBSTACLE_SLOWDOWN;
                this->collision_data_ = OBSTACLE_SLOWDOWN;

            }
        }
    }

    collision_data_pub_.publish(collision_detector_msg);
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

    double critical_lateral_distance = (VEHICLE_WIDTH_)/2.0 + SAFETY_MARGIN_;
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
        getBothSidesPoints(current_state_.x, current_state_.y, current_state_.yaw, vehicle_width/2, safety_margin, height);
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
    CollisionDetector collision_detector_obj;
    ros::spin();
    return 0;
}
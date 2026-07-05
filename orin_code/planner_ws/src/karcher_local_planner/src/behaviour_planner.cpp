#include "karcher_local_planner/behaviour_planner.h"

// Constructor
BehaviourPlanner::BehaviourPlanner() : tf_listener(tf_buffer)
{
    ros::NodeHandle private_nh("~");

    // Subscribing Topics
    std::string odom_topic_;
    std::string global_path_topic_;
    std::string collision_data_topic_;
    std::string steering_angle_topic_;

    // Publishing Topic
    std::string behaviour_topic_;

    /******************** Parameters from launch file ********************/
    // Topic names
    ROS_ASSERT(private_nh.getParam("odom_topic", odom_topic_));
    ROS_ASSERT(private_nh.getParam("global_path_topic", global_path_topic_));
    ROS_ASSERT(private_nh.getParam("collision_data", collision_data_topic_));
    ROS_ASSERT(private_nh.getParam("behaviour_topic", behaviour_topic_));

    // Planning Frequency
    ROS_ASSERT(private_nh.getParam("planning_frequency", planning_frequency_));

    // Speed settings
    ROS_ASSERT(private_nh.getParam("transit_speed", TRANSIT_SPEED_));
    ROS_ASSERT(private_nh.getParam("clean_speed", CLEAN_SPEED_));
    
    // Thresholds
    ROS_ASSERT(private_nh.getParam("angle_diff_threshold", ANGLE_DIFF_THRESHOLD_));
    ROS_ASSERT(private_nh.getParam("dynamic_obstacle_wait_time", DYNAMIC_OBSTACLE_WAIT_TIME_));
    ROS_ASSERT(private_nh.getParam("endpoint_stop_radius", ENDPOINT_STOP_RADIUS_));
    ROS_ASSERT(private_nh.getParam("endpoint_slowdown_radius", ENDPOINT_SLOWDOWN_RADIUS_));
    ROS_ASSERT(private_nh.getParam("turning_slowdown_radius", TURNING_SLOWDOWN_RADIUS_));

    /******************** Subscribe and Advertise ********************/
    // Subscribe
    odom_sub_ = nh.subscribe(odom_topic_, 1, &BehaviourPlanner::odomCallback, this);
    global_path_sub_ = nh.subscribe(global_path_topic_, 1, &BehaviourPlanner::globalPathCallback, this);
    collision_data_sub_ = nh.subscribe(collision_data_topic_, 1, &BehaviourPlanner::collisionDetectorCallback, this);

    // Advertise
    behaviour_pub_ = nh.advertise<std_msgs::Float64>(behaviour_topic_, 1);

    // Timer
    timer = nh.createTimer(ros::Duration(1.0 / planning_frequency_), &BehaviourPlanner::mainTimerCallback, this);

    /******************** Initialize Class Variables ********************/ 
    odom_flag_ = false;        
    collision_data_flag_ = false; 

    ROS_INFO("Behaviour Planner: Ready!");
};

void BehaviourPlanner::mainTimerCallback(const ros::TimerEvent& timer_event)
{
    // Check if all necessary information is received
    if(global_path_.empty())
    {
        ROS_WARN("Behaviour Planner: No Global Path!");
        return;
    }
    if(!odom_flag_)
    {
        ROS_WARN("Behaviour Planner: Odom data not received!");
        return;
    }
    if(!collision_data_flag_)
    {
        ROS_WARN("Behaviour Planner: Collision detector data not received!");
        return;
    }

    if(dynamic_obstacle_counter_ == 0)
    {
        checkSpecialWaypoints();
        publishBehaviour();
    }
    else if(dynamic_obstacle_counter_ == DYNAMIC_OBSTACLE_WAIT_TIME_*planning_frequency_) 
    {
        dynamic_obstacle_counter_ = 0;
    }
    else
    {
        ROS_WARN("Stopping for dynamic obstacle!");
        dynamic_obstacle_counter_++;
        ROS_INFO("counter: %d", dynamic_obstacle_counter_);
    }
}

void BehaviourPlanner::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
{
    current_state_.v = odom_msg->twist.twist.linear.x;

    geometry_msgs::TransformStamped transform_stamped;
    try
    {
        transform_stamped = tf_buffer.lookupTransform("world", "odom", ros::Time(0));
    }
    catch (tf2::TransformException& ex)
    {
        ROS_WARN("%s", ex.what());
        return;
    }
    geometry_msgs::PoseStamped pose_before_transform, pose_after_transform;
    pose_before_transform.header.frame_id = odom_msg->header.frame_id;
    pose_before_transform.header.stamp = odom_msg->header.stamp;
    pose_before_transform.pose = odom_msg->pose.pose;
    tf2::doTransform(pose_before_transform, pose_after_transform, transform_stamped);
    tf::Quaternion q(pose_after_transform.pose.orientation.x, pose_after_transform.pose.orientation.y,
                    pose_after_transform.pose.orientation.z, pose_after_transform.pose.orientation.w);
    tf::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, current_state_.yaw);

    // Current XY of robot (world frame)
    current_state_.x = pose_after_transform.pose.position.x;
    current_state_.y = pose_after_transform.pose.position.y;

    odom_flag_ = true;
}

void BehaviourPlanner::globalPathCallback(const karcher_local_planner::WaypointArray::ConstPtr& global_path_msg)
{
    if(!global_path_msg->waypoints.empty())
    {
        // fill the global_path and turning_points vector 
        global_path_.clear();
        turning_points_.clear();
        for(int i = 0; i < global_path_msg->waypoints.size(); i++)
        {
            Waypoint wp;
            wp.x = global_path_msg->waypoints[i].x;
            wp.y = global_path_msg->waypoints[i].y;
            wp.heading = global_path_msg->waypoints[i].heading;
            wp.id = global_path_msg->waypoints[i].id;
            global_path_.push_back(wp);

            if(i > 0 && wp.id == 1) // check if it is turning point in the cleaning zone
            {
                double angle_diff = PlannerHelpers::angleBetweenTwoAnglesPositive(global_path_msg->waypoints[i].heading, global_path_msg->waypoints[i-1].heading)*RAD2DEG;
                if(angle_diff > ANGLE_DIFF_THRESHOLD_)
                    turning_points_.push_back(wp);
            }
        }
        
        // set the endpoint
        endpoint_.x = global_path_msg->waypoints.back().x;
        endpoint_.y = global_path_msg->waypoints.back().y;
    }
}

// get desired_mode from collision detector node
void BehaviourPlanner::collisionDetectorCallback(const std_msgs::Int16::ConstPtr& collision_msg)
{
    collision_mode_ = collision_msg->data;
    collision_data_flag_ = true;
}

// desired mode for current position relative to special waypoints (i.e. endpoint; turning points; cleaning points)
void BehaviourPlanner::checkSpecialWaypoints()
{
    // check if near endpoint
    distance_to_endpoint_ = distance2points(current_state_, endpoint_);
    if(distance_to_endpoint_ <= ENDPOINT_STOP_RADIUS_)
    {
        waypoint_mode_ = ENDPOINT_STOP;
        return;
    }
    else if(distance_to_endpoint_ <= ENDPOINT_SLOWDOWN_RADIUS_)
    {
        waypoint_mode_ = ENDPOINT_SLOWDOWN;
        return;
    }

    // check if near turning point
    for(int i = 0; i < turning_points_.size(); i++)
    {
        distance_to_turning_point_ = distance2points(current_state_, turning_points_[i]);
        if(distance_to_turning_point_ <= TURNING_SLOWDOWN_RADIUS_)
        {
            waypoint_mode_ = TURNING_SLOWDOWN;
            return;
        }
    }

    // check waypoint type (i.e. transit or clean)
    Waypoint current_pos;
    current_pos.x = current_state_.x; current_pos.y = current_state_.y; current_pos.heading = current_state_.yaw; 
    int closest_index = PlannerHelpers::getClosestNextWaypointIndex(global_path_, current_pos);
    if(global_path_[closest_index].id == 1)
    {
        waypoint_mode_ = CLEAN;
    }
    else
    {
        waypoint_mode_ = TRANSIT;
    }
}

void BehaviourPlanner::publishBehaviour()
{
    std_msgs::Float64 behaviour_msg;

    int final_mode = std::min(collision_mode_, waypoint_mode_);  // choose most conservative mode

    switch(final_mode)
    {
        case DYNAMIC_OBSTACLE_STOP:
        dynamic_obstacle_counter_ = 1;
        ROS_WARN("Dynamic obstacle detected!");
        behaviour_msg.data = 0.0;
        break;

        case STATIC_OBSTACLE_STOP:
        ROS_WARN("Static obstacle detected!");
        behaviour_msg.data = 0.0;
        break;

        case ENDPOINT_STOP:
        ROS_WARN("Destination reached!");
        behaviour_msg.data = 0.0;
        break;

        case OBSTACLE_SLOWDOWN:
        ROS_WARN("Slowing down for obstacles!");
        behaviour_msg.data = 0.5;  // TODO
        break;

        case ENDPOINT_SLOWDOWN:
        ROS_WARN("Slowing down at endpoint!");
        behaviour_msg.data = TRANSIT_SPEED_ * (distance_to_endpoint_ - ENDPOINT_STOP_RADIUS_) / (ENDPOINT_SLOWDOWN_RADIUS_ - ENDPOINT_STOP_RADIUS_);
        break;

        case TURNING_SLOWDOWN:
        ROS_WARN("Slowing down at turning point!");
        behaviour_msg.data = CLEAN_SPEED_;  
        break;

        case CLEAN:
        ROS_INFO("Clean mode");
        behaviour_msg.data = CLEAN_SPEED_;  
        break;

        case TRANSIT:
        ROS_INFO("Transit mode");
        behaviour_msg.data = TRANSIT_SPEED_;        
        break;
    }

    behaviour_pub_.publish(behaviour_msg);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "behaviour_planner_node");
    BehaviourPlanner behaviour_planner_obj;
    ros::spin();
    return 0;
}
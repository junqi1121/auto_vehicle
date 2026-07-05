#include "karcher_local_planner/karcher_controller.h"

// Constructor
KarcherController::KarcherController() : tf_listener(tf_buffer)
{
    ros::NodeHandle private_nh("~");

    // Subscribing Topics
    std::string odom_topic_;
    std::string local_trajectory_topic_;
    
    // Publishing Topics
    std::string cmd_vel_topic_;
    std::string steering_angle_topic_;
    std::string cross_track_error_topic_;

    /******************** Parameters from launch file ********************/
    // Controller Frequency
    ROS_ASSERT(private_nh.getParam("controller_frequency", controller_frequency_));

    // Topic Names
    ROS_ASSERT(private_nh.getParam("odom_topic", odom_topic_));
    ROS_ASSERT(private_nh.getParam("local_trajectory_topic", local_trajectory_topic_));

    ROS_ASSERT(private_nh.getParam("cmd_vel_topic", cmd_vel_topic_));
    ROS_ASSERT(private_nh.getParam("steering_angle_topic", steering_angle_topic_));
    ROS_ASSERT(private_nh.getParam("cross_track_error_topic", cross_track_error_topic_));

    // Vehicle Constraints
    ROS_ASSERT(private_nh.getParam("max_speed", MAX_SPEED_)); 
    ROS_ASSERT(private_nh.getParam("min_speed", MIN_SPEED_));  
    ROS_ASSERT(private_nh.getParam("max_steering_angle", MAX_STEERING_ANGLE_));  
    ROS_ASSERT(private_nh.getParam("wheelbase_length", WHEELBASE_LENGTH_));    

    // PID Controller
    ROS_ASSERT(private_nh.getParam("Kp", Kp_));
    ROS_ASSERT(private_nh.getParam("Ki", Ki_));
    ROS_ASSERT(private_nh.getParam("Kd", Kd_));
    ROS_ASSERT(private_nh.getParam("dt", dt_));

    // Stanley Controller
    ROS_ASSERT(private_nh.getParam("num_lookahead_points", NUM_LOOKAHEAD_POINTS_));
    ROS_ASSERT(private_nh.getParam("stanley_overall_gain", STANLEY_OVERALL_GAIN_));
    ROS_ASSERT(private_nh.getParam("track_error_gain", TRACK_ERROR_GAIN_));
    ROS_ASSERT(private_nh.getParam("min_points_separation", MIN_POINTS_SEPARATION_));
    ROS_ASSERT(private_nh.getParam("max_points_separation", MAX_POINTS_SEPARATION_));

    /******************** Subscribe and Advertise ********************/
    // Subscribe 
    odom_sub_ = nh.subscribe(odom_topic_, 1, &KarcherController::odomCallback, this);
    local_trajectory_sub_ = nh.subscribe(local_trajectory_topic_, 1, &KarcherController::localTrajectoryCallback, this);

    // Advertise
    cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 1);
    steering_angle_pub_ = nh.advertise<std_msgs::Float64>(steering_angle_topic_, 1);
    cross_track_error_pub_ = nh.advertise<std_msgs::Float64>(cross_track_error_topic_, 1);

    // Timer
    timer = nh.createTimer(ros::Duration(1.0 / controller_frequency_), &KarcherController::mainTimerCallback, this);

    /******************** Initialize Class Variables ********************/ 
    odom_flag_ = false;

    ROS_INFO("Karcher Controller: Ready!"); 
};

void KarcherController::mainTimerCallback(const ros::TimerEvent& timer_event)
{
    // Check if all necessary information is received
    if(local_trajectory_.empty())
    {
        ROS_WARN("Karcher Controller: Local trajectory not received!");
        return;
    }
    if(!odom_flag_)
    {
        ROS_WARN("Karcher Controller: Odom data not received!");
        return;
    }

    publishCmdVel();
}

void KarcherController::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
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

    // Current XY of robot (map frame)
    current_state_.x = pose_after_transform.pose.position.x;
    current_state_.y = pose_after_transform.pose.position.y;

    updateVehicleFrontaxleState();

    odom_flag_ = true;
}

void KarcherController::localTrajectoryCallback(const nav_msgs::Path::ConstPtr& local_trajectory_msg)
{
    local_trajectory_.clear();

    Waypoint wp;
    for(int i = 0; i < local_trajectory_msg->poses.size(); i++)
    {
        wp.x = local_trajectory_msg->poses[i].pose.position.x;
        wp.y = local_trajectory_msg->poses[i].pose.position.y;
        wp.speed = local_trajectory_msg->poses[i].pose.position.z;
                                            
        tf::Quaternion q(local_trajectory_msg->poses[i].pose.orientation.x, local_trajectory_msg->poses[i].pose.orientation.y,
                         local_trajectory_msg->poses[i].pose.orientation.z, local_trajectory_msg->poses[i].pose.orientation.w);
        tf::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, wp.heading);        

        local_trajectory_.push_back(wp);
    }
}

void KarcherController::publishCmdVel()
{   
    geometry_msgs::Twist cmd_vel_msg;
    std_msgs::Float64 steering_angle_msg;

    double steering_angle = calculateSteeringAngle();

    if(steering_angle != ERROR_VALUE_)
    {
        // cmd_vel_msg.linear.x = calculateSpeed();
        cmd_vel_msg.linear.x = local_trajectory_.front().speed;
        cmd_vel_msg.angular.z = steering_angle;
        steering_angle_msg.data = steering_angle;
    }
    else
    {
        cmd_vel_msg.linear.x = 0;
        cmd_vel_msg.angular.z = 0;
        steering_angle_msg.data = 0;
    }

    std::cout << "output speed: " << cmd_vel_msg.linear.x << std::endl;
    std::cout << "output steering angle: " << cmd_vel_msg.angular.z << std::endl;
    
    steering_angle_pub_.publish(steering_angle_msg);
    cmd_vel_pub_.publish(cmd_vel_msg);
}

void KarcherController::updateVehicleFrontaxleState()
{
    // Current XY of robot (map frame)
    frontaxle_state_.x = current_state_.x + (WHEELBASE_LENGTH_ * std::cos(current_state_.yaw));
    frontaxle_state_.y = current_state_.y + (WHEELBASE_LENGTH_ * std::sin(current_state_.yaw));
    frontaxle_state_.yaw = current_state_.yaw;
    frontaxle_state_.v = current_state_.v;
}

double KarcherController::calculateSteeringAngle()
{
    if(!local_trajectory_.empty())
    {
        const int next_frontlink_wp_id = PlannerHelpers::getClosestNextWaypointIndex(local_trajectory_, frontaxle_state_);
        const int wp_id = next_frontlink_wp_id + NUM_LOOKAHEAD_POINTS_;
        
        // If the current path is too short, return error value
        if(local_trajectory_.size() < wp_id + 2)
        {
            ROS_ERROR("Karcher Controller: Output Path Too Short! No output steering angle!");
            return ERROR_VALUE_;
        }
        else
        {
            // First Term
            const double delta_yaw = PlannerHelpers::unifyAngleRange(local_trajectory_[wp_id].heading - current_state_.yaw);

            // Second Term
            const double c = distance2points(local_trajectory_[wp_id], local_trajectory_[wp_id+1]);
            // if two waypoints overlap, return error value
            if(c <= MIN_POINTS_SEPARATION_)
            {
                return ERROR_VALUE_;
            }
            const double a = distance2points(frontaxle_state_, local_trajectory_[wp_id]);
            const double b = distance2points(frontaxle_state_, local_trajectory_[wp_id+1]);
            // if the vehicle is too far from the waypoint, return error value
            if(a >= MAX_POINTS_SEPARATION_ || b >= MAX_POINTS_SEPARATION_)
            {
                ROS_WARN("Karcher Controller: Vehicle is too far from the path! No output steering angle!");
                return ERROR_VALUE_;
            }

            const double p = (a + b + c) / 2.0;
            const double triangle_area = sqrt(p * (p - a) * (p - b) * (p - c));
            const double x = triangle_area * 2.0 / c;
            const double u = fmax(1.0, current_state_.v);

            // Angle of std::vector vehicle -> waypoint
            const double vectors_angle_diff = atan2(frontaxle_state_.y - local_trajectory_[wp_id].y, frontaxle_state_.x - local_trajectory_[wp_id].x) - local_trajectory_[wp_id].heading;
            const double vectors_angle_diff_unified = PlannerHelpers::unifyAngleRange(vectors_angle_diff);
            const int direction = vectors_angle_diff_unified < 0 ? 1 : -1;

            // Final Angle
            double steering_angle = STANLEY_OVERALL_GAIN_ * (delta_yaw + direction * atan(TRACK_ERROR_GAIN_ * x / u));
            // Check if exceed max steering angle
            steering_angle = PlannerHelpers::limitWithinRange(steering_angle, -MAX_STEERING_ANGLE_, MAX_STEERING_ANGLE_);
            
            std_msgs::Float64 error_msg;
            error_msg.data = x;
            cross_track_error_pub_.publish(error_msg);

            return steering_angle;
        }
    }
    else
    {
        return ERROR_VALUE_;
    }
    
}

double KarcherController::calculateSpeed()
{
    double trans_x = 0;     // no control cmd
    
    error_v_prev_ = error_v_;
    
    error_v_ = local_trajectory_.front().speed - current_state_.v;

    //implement a PID control here
    I_v_ += dt_*error_v_;
    
    double D_v = (error_v_ - error_v_prev_) / dt_;

    if(fabs(error_v_) > 0.01) 
    {
        trans_x = Kp_ * error_v_ + Ki_ * I_v_ + Kd_ * D_v;
    }
    else 
    {
        trans_x = local_trajectory_.front().speed;
    }    
    
    if(trans_x > local_trajectory_.front().speed || trans_x > MAX_SPEED_) trans_x = fmin(local_trajectory_.front().speed, MAX_SPEED_);
    if(trans_x < MIN_SPEED_) trans_x = MIN_SPEED_;
    
    return trans_x;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "karcher_controller_node");
    KarcherController karcher_controller_obj;  
    ros::spin();
    return 0;
}
#include "karcher_local_planner/karcher_local_planner_node.h"

// Constructor
KarcherLocalPlannerNode::KarcherLocalPlannerNode() : tf_listener(tf_buffer)
{
    ros::NodeHandle private_nh("~");

    // Subscribing Topics
    std::string odom_topic_;
    std::string detected_objects_topic_;
    std::string global_path_topic_;
    std::string behaviour_topic_;

    // Publishing Topics
    std::string current_pose_rviz_topic_;
    std::string car_footprint_rviz_topic_;
    std::string safety_box_rviz_topic_;
    std::string global_path_rviz_topic_;
    std::string extracted_path_rviz_topic_;
    std::string roll_outs_rviz_topic_;
    std::string weighted_trajectories_rviz_topic_;
    std::string selected_path_rviz_topic_;
    std::string local_trajectory_topic_;
    std::string cmd_vel_topic_;

    /******************** Parameters from launch file ********************/
    // Topic Names
    ROS_ASSERT(private_nh.getParam("odom_topic", odom_topic_));
    ROS_ASSERT(private_nh.getParam("detected_objects_topic", detected_objects_topic_));
    ROS_ASSERT(private_nh.getParam("global_path_topic", global_path_topic_));
    ROS_ASSERT(private_nh.getParam("behaviour_topic", behaviour_topic_));

    ROS_ASSERT(private_nh.getParam("current_pose_rviz_topic", current_pose_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("car_footprint_rviz_topic", car_footprint_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("safety_box_rviz_topic", safety_box_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("global_path_rviz_topic", global_path_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("extracted_path_rviz_topic", extracted_path_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("roll_outs_rviz_topic", roll_outs_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("weighted_trajectories_rviz_topic", weighted_trajectories_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("selected_path_rviz_topic", selected_path_rviz_topic_));
    ROS_ASSERT(private_nh.getParam("local_trajectory_topic", local_trajectory_topic_));
    ROS_ASSERT(private_nh.getParam("cmd_vel_topic", cmd_vel_topic_));

    // Planning Frequency
    ROS_ASSERT(private_nh.getParam("planning_frequency", planning_frequency_));

    // Vehicle Dimensions
    ROS_ASSERT(private_nh.getParam("vehicle_width", VEHICLE_WIDTH_));  
    ROS_ASSERT(private_nh.getParam("vehicle_length", VEHICLE_LENGTH_));       
    ROS_ASSERT(private_nh.getParam("wheelbase_length", WHEELBASE_LENGTH_));  

    // Vehicle Constraints
    ROS_ASSERT(private_nh.getParam("max_speed", MAX_SPEED_));    
    ROS_ASSERT(private_nh.getParam("min_speed", MIN_SPEED_));
    ROS_ASSERT(private_nh.getParam("max_acceleration", MAX_ACCELERATION_)); 
    ROS_ASSERT(private_nh.getParam("max_deceleration", MAX_DECELERATION_));
    ROS_ASSERT(private_nh.getParam("max_steering_angle", MAX_STEERING_ANGLE_)); 
    
    // Vehicle Footprint
    ROS_ASSERT(private_nh.getParam("long_safety_margin", LONG_SAFETY_MARGIN_)); 
    ROS_ASSERT(private_nh.getParam("lat_safety_margin", LAT_SAFETY_MARGIN_));      

    // Roll-out Generation
    ROS_ASSERT(private_nh.getParam("min_planning_distance", MIN_PLANNING_DISTANCE_)); 
    ROS_ASSERT(private_nh.getParam("num_roll_outs", NUM_ROLL_OUTS_));
    ROS_ASSERT(private_nh.getParam("path_density", PATH_DENSITY_));  
    ROS_ASSERT(private_nh.getParam("roll_out_density", ROLL_OUT_DENSITY_));
    ROS_ASSERT(private_nh.getParam("car_tip_margin", CAR_TIP_MARGIN_));
    ROS_ASSERT(private_nh.getParam("roll_in_margin", ROLL_IN_MARGIN_));
    ROS_ASSERT(private_nh.getParam("roll_in_speed_factor", ROLL_IN_SPEED_FACTOR_)); 
    ROS_ASSERT(private_nh.getParam("sampling_in_margin", SAMPLING_IN_MARGIN_));  
    ROS_ASSERT(private_nh.getParam("sampling_out_margin", SAMPLING_OUT_MARGIN_));     

    // Smoothing weights
    ROS_ASSERT(private_nh.getParam("smooth_data_weight", SMOOTH_DATA_WEIGHT_));
    ROS_ASSERT(private_nh.getParam("smooth_weight", SMOOTH_WEIGHT_));
    ROS_ASSERT(private_nh.getParam("smooth_tolerance", SMOOTH_TOLERANCE_));

    // Cost Function Weights
    ROS_ASSERT(private_nh.getParam("center_weight", CENTER_WEIGHT_));
    ROS_ASSERT(private_nh.getParam("transition_weight", TRANSITION_WEIGHT_));
    ROS_ASSERT(private_nh.getParam("curvature_weight", CURVATURE_WEIGHT_));

    // Seclected Trajectory 
    ROS_ASSERT(private_nh.getParam("min_selected_points", MIN_SELECTED_POINTS_)); 
    ROS_ASSERT(private_nh.getParam("max_selected_points", MAX_SELECTED_POINTS_)); 

    // Stanley Controller
    ROS_ASSERT(private_nh.getParam("num_lookahead_points", NUM_LOOKAHEAD_POINTS_));
    ROS_ASSERT(private_nh.getParam("stanley_overall_gain", STANLEY_OVERALL_GAIN_));
    ROS_ASSERT(private_nh.getParam("track_error_gain", TRACK_ERROR_GAIN_));
    ROS_ASSERT(private_nh.getParam("min_points_separation", MIN_POINTS_SEPARATION_));
    ROS_ASSERT(private_nh.getParam("max_points_separation", MAX_POINTS_SEPARATION_));

    /******************** Subscribe and Advertise ********************/
    // Subscribe 
    odom_sub_ = nh.subscribe(odom_topic_, 1, &KarcherLocalPlannerNode::odomCallback, this);
    detected_objects_sub_ = nh.subscribe(detected_objects_topic_, 1, &KarcherLocalPlannerNode::detectedObjectsCallback, this);
    global_path_sub_ = nh.subscribe(global_path_topic_, 1, &KarcherLocalPlannerNode::globalPathCallback, this);
    behaviour_sub_ = nh.subscribe(behaviour_topic_, 1, &KarcherLocalPlannerNode::behaviourCallback, this);

    // Advertise
    current_pose_rviz_pub_ = nh.advertise<geometry_msgs::PoseStamped>(current_pose_rviz_topic_, 1, true);
    car_footprint_rviz_pub_ = nh.advertise<visualization_msgs::Marker>(car_footprint_rviz_topic_, 1, true);
    safety_box_rviz_pub_ = nh.advertise<visualization_msgs::Marker>(safety_box_rviz_topic_, 1, true);
    global_path_rviz_pub_ = nh.advertise<nav_msgs::Path>(global_path_rviz_topic_, 1, true);
    extracted_path_rviz_pub_ = nh.advertise<nav_msgs::Path>(extracted_path_rviz_topic_, 1, true);
    roll_outs_rviz_pub_ = nh.advertise<visualization_msgs::MarkerArray>(roll_outs_rviz_topic_, 1, true);
    weighted_trajectories_rviz_pub_ = nh.advertise<visualization_msgs::MarkerArray>(weighted_trajectories_rviz_topic_, 1, true);
    selected_path_rviz_pub_ = nh.advertise<nav_msgs::Path>(selected_path_rviz_topic_, 1, true);
    local_trajectory_pub_ = nh.advertise<nav_msgs::Path>(local_trajectory_topic_, 1, true);
    cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 1, true);

    // Timer
    timer = nh.createTimer(ros::Duration(1.0 / planning_frequency_), &KarcherLocalPlannerNode::mainTimerCallback, this);

    /******************** Initialize Class Variables ********************/ 
    odom_flag_ = false;
    behaviour_flag_ = false;

    prev_trajectory_index_ = NUM_ROLL_OUTS_/2;
    desired_speed_ = 0;
    min_index_ = NUM_ROLL_OUTS_/2;

    prev_speed = 0;
    total_time = 0;
    total_distance = 0;

    // xy_file.open("../catkin_ws/src/karcher_local_planner/plots/xy.txt");
    // vs_file.open("../catkin_ws/src/karcher_local_planner/plots/vs.txt");
    // vt_file.open("../catkin_ws/src/karcher_local_planner/plots/vt.txt");
    // ks_file.open("../catkin_ws/src/karcher_local_planner/plots/ks.txt");

    ROS_INFO("Karcher Local Planner Node: Ready!"); 
};

void KarcherLocalPlannerNode::mainTimerCallback(const ros::TimerEvent& timer_event)
{
    // Check if all necessary information is received
    if(global_path_.empty())
    {
        ROS_WARN("Karcher Local Planner Node: No Global Path!");
        return;
    }
    if(!odom_flag_)
    {
        ROS_WARN("Karcher Local Planner Node: Odom data not received!");
        return;
    }
    if(detected_objects_.empty())
    {
        ROS_WARN("Karcher Local Planner Node: No Detected Objects!");
        return;
    }
    if(!behaviour_flag_)
    {
        ROS_WARN("Karcher Local Planner Node: Behaviour data not received!");
        return;
    }

    // Update start state for roll-out generation
    updateStartState();
    
    // Step 1: Extract global path section
    if(!extractGlobalPathSection())
    {
        publishCmdVel();
        publishLocalTrajectory();
        roll_outs_.clear();
        visualizeResults();
        return;
    } 

    // Step 2: Generate roll-outs
    generateRollOuts();

    // Step 3: Check for collisions in roll-outs
    checkCollisions();

    // Step 4: Assign costs
    assignCosts();

    // Step 5: Insert selected waypoints into selected_path
    bool inserted = insertSelectedWaypoints();

    // Step 6: Generate speed profile for selected_path
    generateSpeedProfile();

    // Step 7: Check feasibility of selected trajectory
    if (!checkFeasibility())
    {
        ROS_WARN("Karcher Local Planner Node: Trajectory not feasible!");
        selected_path_.clear();
    }
    
    // If reach this point, publish cmd_vel
    publishCmdVel();

    // Publish local trajectory to controller
    publishLocalTrajectory();

    // Visualize all paths
    visualizeResults();
}

void KarcherLocalPlannerNode::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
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

    updateVehicleFrontaxleState();

    // Visualize current pose
    geometry_msgs::PoseStamped pose;
    VisualizationHelpers::createCurrentPoseMarker(current_state_, pose);
    current_pose_rviz_pub_.publish(pose);

    // Visualize car footprint
    Mat3 invRotationMat(current_state_.yaw - M_PI_2);
    Mat3 invTranslationMat(current_state_.x, current_state_.y);

    Waypoint bottom_left;
    bottom_left.x = -VEHICLE_WIDTH_/2.0;
    bottom_left.y = -VEHICLE_LENGTH_/2.0 + WHEELBASE_LENGTH_/2.0;

    Waypoint bottom_right;
    bottom_right.x = VEHICLE_WIDTH_/2.0;
    bottom_right.y = -VEHICLE_LENGTH_/2.0 + WHEELBASE_LENGTH_/2.0;

    Waypoint top_right;
    top_right.x = VEHICLE_WIDTH_/2.0;
    top_right.y = WHEELBASE_LENGTH_/2.0 + VEHICLE_LENGTH_/2.0;

    Waypoint top_left;
    top_left.x = -VEHICLE_WIDTH_/2.0;
    top_left.y = WHEELBASE_LENGTH_/2.0 + VEHICLE_LENGTH_/2.0;

    bottom_left = invRotationMat*bottom_left;
    bottom_left = invTranslationMat*bottom_left;

    bottom_right = invRotationMat*bottom_right;
    bottom_right = invTranslationMat*bottom_right;

    top_right = invRotationMat*top_right;
    top_right = invTranslationMat*top_right;

    top_left = invRotationMat*top_left;
    top_left = invTranslationMat*top_left;

    std::vector<Waypoint> car_footprint;
    car_footprint.push_back(bottom_left);
    car_footprint.push_back(bottom_right);
    car_footprint.push_back(top_right);
    car_footprint.push_back(top_left);
    car_footprint.push_back(bottom_left);

    visualization_msgs::Marker car_footprint_marker;
    VisualizationHelpers::createCarFootprintMarker(car_footprint, car_footprint_marker);
    car_footprint_rviz_pub_.publish(car_footprint_marker);

    // Visualize safety box
    double critical_lateral_distance = VEHICLE_WIDTH_/2.0 + LAT_SAFETY_MARGIN_;
    double critical_long_front_distance = WHEELBASE_LENGTH_/2.0 + VEHICLE_LENGTH_/2.0 + LONG_SAFETY_MARGIN_;
    double critical_long_back_distance = VEHICLE_LENGTH_/2.0 + LONG_SAFETY_MARGIN_ - WHEELBASE_LENGTH_/2.0;

    bottom_left.x = -critical_lateral_distance;
    bottom_left.y = -critical_long_back_distance;

    bottom_right.x = critical_lateral_distance;
    bottom_right.y = -critical_long_back_distance;

    top_right.x = critical_lateral_distance;
    top_right.y = critical_long_front_distance;

    top_left.x = -critical_lateral_distance;
    top_left.y = critical_long_front_distance;

    bottom_left = invRotationMat*bottom_left;
    bottom_left = invTranslationMat*bottom_left;

    bottom_right = invRotationMat*bottom_right;
    bottom_right = invTranslationMat*bottom_right;

    top_right = invRotationMat*top_right;
    top_right = invTranslationMat*top_right;

    top_left = invRotationMat*top_left;
    top_left = invTranslationMat*top_left;

    std::vector<Waypoint> safety_box;
    safety_box.push_back(bottom_left);
    safety_box.push_back(bottom_right);
    safety_box.push_back(top_right);
    safety_box.push_back(top_left);
    safety_box.push_back(bottom_left);

    visualization_msgs::Marker safety_box_marker;
    VisualizationHelpers::createSafetyBoxMarker(safety_box, safety_box_marker);
    safety_box_rviz_pub_.publish(safety_box_marker);

    if(!odom_flag_)
    {
        odom_flag_ = true;
        prev_wp.x = current_state_.x;
        prev_wp.y = current_state_.y;
    }
}

void KarcherLocalPlannerNode::detectedObjectsCallback(const autoware_msgs::DetectedObjectArray::ConstPtr& detected_objects_msg)
{
    detected_objects_.clear();

    // geometry_msgs/PolygonStamped  -->  convex_hull
    for(int i = 0; i < detected_objects_msg->objects.size(); i++)   // for each obstacle
    {
        // filter: check approx distance between start state and detected object using 3D BB info
        Waypoint obj_center;
        obj_center.x = detected_objects_msg->objects[i].pose.position.x;
        obj_center.y = detected_objects_msg->objects[i].pose.position.y;

        double obj_length = fmax(detected_objects_msg->objects[i].dimensions.x, detected_objects_msg->objects[i].dimensions.y);
        double dist_to_obj_center = distance2points(start_state_, obj_center);
        if(dist_to_obj_center - obj_length - VEHICLE_LENGTH_ > 50) continue;

        DetectedObject object;

        object.velocity.push_back(detected_objects_msg->objects[i].velocity.linear.x);
        object.velocity.push_back(detected_objects_msg->objects[i].velocity.linear.y);

        for(int j = 0; j < detected_objects_msg->objects[i].convex_hull.polygon.points.size(); j++)    // for each point in the obstacle
        {
            Waypoint p;
            p.x = detected_objects_msg->objects[i].convex_hull.polygon.points[j].x;
            p.y = detected_objects_msg->objects[i].convex_hull.polygon.points[j].y;
            object.convex_hull.points.push_back(p);
        }

        detected_objects_.push_back(object);
    }
}

void KarcherLocalPlannerNode::globalPathCallback(const karcher_local_planner::WaypointArray::ConstPtr& global_path_msg)
{
    global_path_.clear();

    Waypoint wp;
    for(int i = 0; i < global_path_msg->waypoints.size(); i++)
    {
        wp.x = global_path_msg->waypoints[i].x;
        wp.y = global_path_msg->waypoints[i].y;
        wp.heading = global_path_msg->waypoints[i].heading;
        wp.left_width = global_path_msg->waypoints[i].left_width;
        wp.right_width = global_path_msg->waypoints[i].right_width;
        wp.wp_speed = MAX_SPEED_;

        global_path_.push_back(wp);
    }

    PlannerHelpers::calculateHeadings(global_path_);

    nav_msgs::Path path;
    VisualizationHelpers::createGlobalPathMarker(global_path_, path);
    global_path_rviz_pub_.publish(path);
}

void KarcherLocalPlannerNode::behaviourCallback(const std_msgs::Float64::ConstPtr& behaviour_msg)
{
    desired_speed_ = behaviour_msg->data;
    behaviour_flag_ = true;
}

void KarcherLocalPlannerNode::publishCmdVel()
{
    geometry_msgs::Twist cmd_vel_msg;

    if(!selected_path_.empty())
    {
        double steering_angle = calculateSteeringAngle();

        if(steering_angle != ERROR_VALUE_)
        {
            cmd_vel_msg.linear.x = fmax(selected_path_.front().speed, 0.1); // temporarily do this because cannot output acceleration yet
            cmd_vel_msg.angular.z = steering_angle;

            std_msgs::Float64 steering_angle_msg;
            steering_angle_msg.data = steering_angle;
            // steering_angle_pub_.publish(steering_angle_msg);

            const int next_wp_id = PlannerHelpers::getClosestNextWaypointIndex(selected_path_, current_state_);
            for(int i = 0; i < next_wp_id; i++)
            {
                // double s = distance2points(prev_wp, selected_path_.front());
                // total_distance += s;
                // if(prev_speed + selected_path_.front().speed > 0.01)
                //     total_time += (2.0*s)/(prev_speed + selected_path_.front().speed);            
                // if(xy_file.is_open())
                    // xy_file << current_state_.x << " " << current_state_.y << std::endl;
                //     xy_file << selected_path_.front().x << " " << selected_path_.front().y << std::endl;
                // if(vs_file.is_open())
                //     vs_file << total_distance << " " << selected_path_.front().speed << std::endl;
                // if(vt_file.is_open())
                //     vt_file << total_time << " " << selected_path_.front().speed << std::endl;
                // if(ks_file.is_open())
                //     ks_file << total_distance << " " << selected_path_.front().curvature << std::endl;
                // prev_wp = selected_path_.front();
                // prev_speed = selected_path_.front().speed;
                selected_path_.pop_front();
            }
        }
        else
        {
            cmd_vel_msg.linear.x = 0;
            cmd_vel_msg.angular.z = 0;
            selected_path_.clear();
            ROS_WARN("Karcher Local PLanner Node: Local trajectory is empty!");
        }
    }
    else
    {
        cmd_vel_msg.linear.x = 0;
        cmd_vel_msg.angular.z = 0;
        ROS_WARN("Karcher Local PLanner Node: Local trajectory is empty!");
    }
    
    // Visualize selected path
    // nav_msgs::Path path;
    // VisualizationHelpers::createSelectedPathMarker(selected_path_, path);
    // selected_path_rviz_pub_.publish(path);

    // cmd_vel_pub_.publish(cmd_vel_msg);
}

void KarcherLocalPlannerNode::updateStartState()
{
    if(selected_path_.empty())
    {
        start_state_.x = current_state_.x;   
        start_state_.y = current_state_.y;
        start_state_.heading = current_state_.yaw;
        start_state_.speed = current_state_.v;
    }
    else 
    {
        start_state_ = selected_path_.back();
    }
}

bool KarcherLocalPlannerNode::extractGlobalPathSection()
{
    extracted_path_.clear();

    if(global_path_.size() < 2) 
    {
        ROS_WARN("Karcher Local Planner Node: Global Path too short!");
        return false;
    }

    RelativeInfo vehicle_info;
    PlannerHelpers::getRelativeInfo(global_path_, start_state_, vehicle_info);
    int nearest_next_wp_index = vehicle_info.front_index;

    // if(distance2points(start_state_, global_path_[nearest_next_wp_index]) > 3)
    if(fabs(vehicle_info.perp_distance) > 3)
    {
        ROS_WARN("Karcher Local Planner Node: Vehicle too far away from global path!");
        return false;
    }
    if(PlannerHelpers::angleBetweenTwoAnglesPositive(start_state_.heading, global_path_[nearest_next_wp_index].heading)*RAD2DEG > 45)
    {
        ROS_WARN("Karcher Local Planner Node: Heading diff between vehicle and waypoint too large!");
        return false;
    }

    // Include perpendicular point projected from vehicle to global path
    if(distance2points(start_state_, global_path_[nearest_next_wp_index]) > PATH_DENSITY_)
        extracted_path_.push_back(vehicle_info.perp_point);
    
    double d = 0;
    for(int i = nearest_next_wp_index; i < global_path_.size(); i++)
    {
        extracted_path_.push_back(global_path_[i]);
        if(i > 0)
            d += distance2points(global_path_[i-1], global_path_[i]);
        if(d > MIN_PLANNING_DISTANCE_)
            break;
    }
    
    PlannerHelpers::fixPathDensity(extracted_path_, PATH_DENSITY_); 

    if(extracted_path_.size() < 5)
    {
        ROS_WARN("Karcher Local Planner Node: Extracted Global Plan too small, Size = %d", (int)extracted_path_.size());
        return false;
    }

    PlannerHelpers::smoothPath(extracted_path_, SMOOTH_TOLERANCE_, SMOOTH_DATA_WEIGHT_, SMOOTH_WEIGHT_);
    PlannerHelpers::calculateHeadings(extracted_path_);

    // Visualize extracted path in rviz
    // nav_msgs::Path path;
    // VisualizationHelpers::createExtractedPathMarker(extracted_path_, path);
    // extracted_path_rviz_pub_.publish(path);
    
    return true;
}

void KarcherLocalPlannerNode::generateRollOuts()
{
    roll_outs_.clear();

    RelativeInfo vehicle_info;
    PlannerHelpers::getRelativeInfo(extracted_path_, start_state_, vehicle_info);
    double initial_perp_distance = vehicle_info.perp_distance;

    // Start and End indices 
    int start_index = 0;
    int end_index = 0;

    // Calculate start index
    double d = 0;
    for(int i = 0; i < extracted_path_.size()-1; i++)
    {
        d += distance2points(extracted_path_[i], extracted_path_[i+1]);
        if(d >= CAR_TIP_MARGIN_) break;        
        start_index++;
    } 

    // Insert points in car tip section
    for(int i = 0; i < NUM_ROLL_OUTS_+1; i++)
        roll_outs_.push_back(std::vector<Waypoint>());

    Waypoint wp;
    for(int i = 0; i < start_index; i++)
    {
        for(int j = 0; j < NUM_ROLL_OUTS_+1; j++)
        {
            wp = extracted_path_[i];
            wp.x = wp.x - initial_perp_distance * cos(wp.heading + M_PI_2);
            wp.y = wp.y - initial_perp_distance * sin(wp.heading + M_PI_2);
            roll_outs_[j].push_back(wp);
        }
    }

    // Calculate end index
    double new_roll_in_margin = ROLL_IN_SPEED_FACTOR_ * start_state_.speed + ROLL_IN_MARGIN_;
    d = 0;
    end_index = start_index;
    for(int i = start_index; i < extracted_path_.size()-1; i++)
    {
        d += distance2points(extracted_path_[i], extracted_path_[i+1]);
        if(d >= new_roll_in_margin) break;
        end_index++;
    }

    // Insert points in roll in section
    int num_roll_in_points = end_index - start_index;
    int central_trajectory_index = NUM_ROLL_OUTS_/2;

    std::vector<double> end_laterals;
    std::vector<double> increments;
    std::vector<double> cumulative_increments;

    for(int i = 0; i < NUM_ROLL_OUTS_+1; i++)
    {
        double end_lateral = ROLL_OUT_DENSITY_ * (i - central_trajectory_index);
        double diff = end_lateral - initial_perp_distance;

        end_laterals.push_back(end_lateral);
        increments.push_back(diff/(double)num_roll_in_points);
        cumulative_increments.push_back(0);
    }

    for(int i = start_index; i < end_index; i++)
    {
        for(int j = 0; j < NUM_ROLL_OUTS_+1; j++)
        {
            wp = extracted_path_[i];
            cumulative_increments[j] += increments[j];
            d = cumulative_increments[j];
            wp.x = wp.x - initial_perp_distance * cos(wp.heading + M_PI_2) - d * cos(wp.heading + M_PI_2);
            wp.y = wp.y - initial_perp_distance * sin(wp.heading + M_PI_2) - d * sin(wp.heading + M_PI_2);
            roll_outs_[j].push_back(wp);
        }
    }

    // Insert final points within minimum planning distance
    d = 0;
    for(int i = end_index; i < extracted_path_.size()-1; i++)
    {
        d += distance2points(extracted_path_[i], extracted_path_[i+1]);
        if(d > MIN_PLANNING_DISTANCE_) break;

        for(int j = 0; j < NUM_ROLL_OUTS_+1; j++)
        {
            wp = extracted_path_[i];
            d = end_laterals[j];
            wp.x = wp.x - d * cos(wp.heading + M_PI_2);
            wp.y = wp.y - d * sin(wp.heading + M_PI_2);
            roll_outs_[j].push_back(wp);
        }
    }

    for(int i = 0; i < NUM_ROLL_OUTS_+1; i++)
    {
        PlannerHelpers::smoothPath(roll_outs_[i], SMOOTH_TOLERANCE_, SMOOTH_DATA_WEIGHT_, SMOOTH_WEIGHT_);
        PlannerHelpers::calculateCurvatures(roll_outs_[i]);
        PlannerHelpers::calculateHeadings(roll_outs_[i]);
    }

    // Visualize roll-outs
    // visualization_msgs::MarkerArray roll_out_marker_array;
    // VisualizationHelpers::createRollOutsMarker(roll_outs_, roll_out_marker_array);
    // roll_outs_rviz_pub_.publish(roll_out_marker_array);
}

// TODO: for detected objects
void KarcherLocalPlannerNode::checkCollisions()
{
    rollout_costs_.clear();

    for(int i = 0; i < roll_outs_.size(); i++)  // for each roll-out
    {
        PathCost rc; rc.bBlocked = false;
        rollout_costs_.push_back(rc);

        for(int j = 0; j < roll_outs_[i].size(); j++)  // for each waypoint in the roll-out
        {
            Mat3 rotationMat(roll_outs_[i][j].heading - M_PI_2);
            Mat3 translationMat(roll_outs_[i][j].x, roll_outs_[i][j].y);

            double critical_lateral_distance = VEHICLE_WIDTH_/2.0 + LAT_SAFETY_MARGIN_;
            double critical_long_front_distance = WHEELBASE_LENGTH_/2.0 + VEHICLE_LENGTH_/2.0 + LONG_SAFETY_MARGIN_;
            double critical_long_back_distance = VEHICLE_LENGTH_/2.0 + LONG_SAFETY_MARGIN_ - WHEELBASE_LENGTH_/2.0;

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

            for(int k = 0; k < detected_objects_.size(); k++)  // for each obstacle
            {
                if(Polygon::polygonsIntersect(safety_box, detected_objects_[k].convex_hull)) 
                {
                    rollout_costs_[i].bBlocked = true;
                    break;
                }
            }

            if(rollout_costs_[i].bBlocked) break;
        }
    }
}

void KarcherLocalPlannerNode::assignCosts()
{
    best_rollout_.bBlocked = false;
    best_rollout_.index = -1;

    // RelativeInfo vehicle_info;
    // PlannerHelpers::getRelativeInfo(extracted_path_, start_state_, vehicle_info);

    if(roll_outs_.size() > 0)
    {
        // Center cost
        int central_index = NUM_ROLL_OUTS_/2;
        for(int i = 0; i < roll_outs_.size(); i++)
        {
            rollout_costs_[i].index = i;
            rollout_costs_[i].relative_index = i - central_index;
            rollout_costs_[i].distance_from_center = ROLL_OUT_DENSITY_*rollout_costs_[i].relative_index;
            rollout_costs_[i].center_cost = fabs(rollout_costs_[i].distance_from_center);
        }

        // Transition cost
        for(int i = 0; i < roll_outs_.size(); i++)
        {
            rollout_costs_[i].transition_cost = fabs(ROLL_OUT_DENSITY_ * (i - prev_trajectory_index_));
        }

        // Curvature cost
        for(int i = 0; i < roll_outs_.size(); i++)
        {
            rollout_costs_[i].curvature_cost = 0;

            for(int j = 0; j < roll_outs_[i].size(); j++)
            {
                rollout_costs_[i].curvature_cost += roll_outs_[i][j].curvature;
            }
        }

        // Normalize costs
        double total_center_costs = 0;
        double total_transition_costs = 0;
        double total_curvature_costs = 0;

        for(int i = 0; i < rollout_costs_.size(); i++)
        {
            total_center_costs += rollout_costs_[i].center_cost;
            total_transition_costs += rollout_costs_[i].transition_cost;
            total_curvature_costs += rollout_costs_[i].curvature_cost;
        }

        for(int i = 0; i < rollout_costs_.size(); i++)
        {
            if(total_center_costs != 0)
                rollout_costs_[i].center_cost = rollout_costs_[i].center_cost / total_center_costs;
            else
                rollout_costs_[i].center_cost = 0;

            if(total_transition_costs != 0)
                rollout_costs_[i].transition_cost = rollout_costs_[i].transition_cost / total_transition_costs;
            else
                rollout_costs_[i].transition_cost = 0;

            if(total_curvature_costs != 0)
                rollout_costs_[i].curvature_cost = rollout_costs_[i].curvature_cost / total_curvature_costs;
            else
                rollout_costs_[i].curvature_cost = 0;

            rollout_costs_[i].cost = (CENTER_WEIGHT_*rollout_costs_[i].center_cost + TRANSITION_WEIGHT_*rollout_costs_[i].transition_cost
                                        + CURVATURE_WEIGHT_*rollout_costs_[i].curvature_cost) / (CENTER_WEIGHT_ + TRANSITION_WEIGHT_ + CURVATURE_WEIGHT_);

            // std::cout << "Index: " << i
            //           << ", Center: " << rollout_costs_[i].center_cost
            //           << ", Transition: " << rollout_costs_[i].transition_cost
            //           << ", Curvature: " << rollout_costs_[i].curvature_cost
            //           << ", Avg: " << rollout_costs_[i].cost
            //           << std::endl;
        }

        // std::cout << "------------------------ " << std::endl;
    }

    min_index_ = -1;
    double min_cost = DBL_MAX;
    
    for(int i = 0; i < rollout_costs_.size(); i++)
    {
        if(!rollout_costs_[i].bBlocked && rollout_costs_[i].cost < min_cost)
        {
            min_cost = rollout_costs_[i].cost;
            min_index_ = i;
        }
    }
   
    if(min_index_ == -1)
    {
        best_rollout_.bBlocked = true;
        best_rollout_.index = -1; 
    }
    else
    {
        best_rollout_ = rollout_costs_[min_index_];
    }

    // Visualize weighted roll-outs
    // visualization_msgs::MarkerArray weighted_roll_out_marker_array;
    // VisualizationHelpers::createWeightedRollOutsMarker(roll_outs_, rollout_costs_, min_index, weighted_roll_out_marker_array);
    // weighted_trajectories_rviz_pub_.publish(weighted_roll_out_marker_array);

    (min_index_ >= 0) ? prev_trajectory_index_ = min_index_ : prev_trajectory_index_ = NUM_ROLL_OUTS_/2;
}

bool KarcherLocalPlannerNode::insertSelectedWaypoints()
{
    int i = best_rollout_.index;
    double margin = PATH_DENSITY_ * 0.01;

    if(i != -1)
    {
        if(selected_path_.empty()) selected_path_.push_back(roll_outs_[i][0]);
         
        if(selected_path_.size() < MIN_SELECTED_POINTS_)
        {
            double distance = 0;
            int next_index = PlannerHelpers::getClosestNextWaypointIndex(roll_outs_[i], start_state_);
            for(int j = next_index; selected_path_.size() < MAX_SELECTED_POINTS_; j++)
            {
                distance += distance2points(selected_path_.back(), roll_outs_[i][j]);
                if(distance < PATH_DENSITY_ - margin) continue;
                selected_path_.push_back(roll_outs_[i][j]);
            }
        }
    
        PlannerHelpers::fixPathDensity(selected_path_, PATH_DENSITY_); 
        PlannerHelpers::fixHeadings(selected_path_); 
        PlannerHelpers::fixCurvatures(selected_path_);

        return true;
    }

    return false;
}

void KarcherLocalPlannerNode::generateSpeedProfile()
{
    if(!selected_path_.empty())
    {   
        double k, s, v_max, local_v_max;

        for(int i = 0; i < selected_path_.size(); i++)
        {
            k = selected_path_[i].curvature; 

            if(i == 0) // for the first waypoint
            {
                s = distance2points(selected_path_[i], current_state_);
                v_max = sqrt(2.0 * MAX_ACCELERATION_ * s + pow(current_state_.v, 2));
            }
            else
            {
                s = distance2points(selected_path_[i-1], selected_path_[i]);
                v_max = sqrt(2.0 * MAX_ACCELERATION_ * s + pow(selected_path_[i-1].speed, 2));
            }

            local_v_max = fmin(desired_speed_, fmin(MAX_SPEED_, v_max));
            
            if(k < 0.05) // small curvature, use local_v_max
            {
                selected_path_[i].speed = local_v_max;
            }
            else  // inversely proportional to curvature
            {
                if(local_v_max > 1)
                {
                    selected_path_[i].speed = local_v_max * (1 - k/1.2);
                }
                else 
                {
                    selected_path_[i].speed = local_v_max * (1 - k/2.5);
                }
                
            }

            // if(selected_path_[i].speed < selected_path_[i-1].speed) // vehicle is decelerating
            // {
            //     double v_min = sqrt(2.0 * MAX_DECELERATION_ * s + pow(selected_path_[i-1].speed, 2));  // account for min achievable speed using max deceleration of vehicle
            //     selected_path_[i].speed = fmax(v_min, selected_path_[i].speed);
            // }
            
        } 

        PlannerHelpers::smoothSpeedProfile(selected_path_, SMOOTH_TOLERANCE_, SMOOTH_DATA_WEIGHT_, SMOOTH_WEIGHT_);
    }      
}

bool KarcherLocalPlannerNode::checkFeasibility()
{
    //  For now, only checks heading
    double angle_diff;

    for(int i = 1; i < selected_path_.size(); i++)
    {
        angle_diff = PlannerHelpers::angleBetweenTwoAnglesPositive(selected_path_[i].heading, selected_path_[i-1].heading);
        if(angle_diff > MAX_STEERING_ANGLE_) return false;
    }
    return true;
}

void KarcherLocalPlannerNode::updateVehicleFrontaxleState()
{
    // Current XY of robot (world frame)
    frontaxle_state_.x = current_state_.x + (WHEELBASE_LENGTH_ * std::cos(current_state_.yaw));
    frontaxle_state_.y = current_state_.y + (WHEELBASE_LENGTH_ * std::sin(current_state_.yaw));
    frontaxle_state_.yaw = current_state_.yaw;
    frontaxle_state_.v = current_state_.v;
}

double KarcherLocalPlannerNode::calculateSteeringAngle()
{
    if(!selected_path_.empty())
    {
        const int next_frontlink_wp_id = PlannerHelpers::getClosestNextWaypointIndex(selected_path_, frontaxle_state_);
        const int wp_id = next_frontlink_wp_id + NUM_LOOKAHEAD_POINTS_;
        
        // If the current path is too short, return error value
        if(selected_path_.size() < wp_id + 2)
        {
            ROS_ERROR("Local Planner: Output Path Too Short! No output steering angle");
            return ERROR_VALUE_;
        }
        else
        {
            // First Term
            const double delta_yaw = PlannerHelpers::unifyAngleRange(selected_path_[wp_id].heading - current_state_.yaw);

            // Second Term
            const double c = distance2points(selected_path_[wp_id], selected_path_[wp_id+1]);
            // if two waypoints overlap, return error value
            if(c <= MIN_POINTS_SEPARATION_)
            {
                return ERROR_VALUE_;
            }
            const double a = distance2points(frontaxle_state_, selected_path_[wp_id]);
            const double b = distance2points(frontaxle_state_, selected_path_[wp_id+1]);
            // if the vehicle is too far from the waypoint, return error value
            if(a >= MAX_POINTS_SEPARATION_ || b >= MAX_POINTS_SEPARATION_)
            {
                ROS_WARN("Local Planner: Vehicle is too far from the path, Regenerate");
                return ERROR_VALUE_;

            }

            const double p = (a + b + c) / 2.0;
            const double triangle_area = sqrt(p * (p - a) * (p - b) * (p - c));
            const double x = triangle_area * 2.0 / c;
            const double u = fmax(1.0, current_state_.v);

            // Angle of std::vector vehicle -> waypoint
            const double vectors_angle_diff = atan2(frontaxle_state_.y - selected_path_[wp_id].y, frontaxle_state_.x - selected_path_[wp_id].x) - selected_path_[wp_id].heading;
            const double vectors_angle_diff_unified = PlannerHelpers::unifyAngleRange(vectors_angle_diff);
            const int direction = vectors_angle_diff_unified < 0 ? 1 : -1;

            // Final Angle
            double steering_angle = STANLEY_OVERALL_GAIN_ * (delta_yaw + direction * atan(TRACK_ERROR_GAIN_ * x / u));
            // Check if exceed max steering angle
            steering_angle = PlannerHelpers::limitWithinRange(steering_angle, -MAX_STEERING_ANGLE_, MAX_STEERING_ANGLE_);

            return steering_angle;
        }
    }
}

void KarcherLocalPlannerNode::publishLocalTrajectory()
{
    // Publish local trajectory
    nav_msgs::Path local_trajectory;
    local_trajectory.header.frame_id = "world";

    for(int i = 0; i < selected_path_.size(); i++)
    {
        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "world";
        pose_stamped.pose.position.x = selected_path_[i].x;
        pose_stamped.pose.position.y = selected_path_[i].y;
        pose_stamped.pose.position.z = selected_path_[i].speed;
        // pose_stamped.pose.position.z = 0;

        geometry_msgs::Quaternion pose_quat = tf::createQuaternionMsgFromYaw(selected_path_[i].heading);
        pose_stamped.pose.orientation = pose_quat;
        
        local_trajectory.poses.push_back(pose_stamped);
    }  

    local_trajectory_pub_.publish(local_trajectory); 
}

void KarcherLocalPlannerNode::visualizeResults()
{
    // Visualize extracted path in rviz
    nav_msgs::Path extracted_path_marker;
    VisualizationHelpers::createExtractedPathMarker(extracted_path_, extracted_path_marker);
    extracted_path_rviz_pub_.publish(extracted_path_marker);

    // Visualize roll-outs
    visualization_msgs::MarkerArray roll_out_marker_array;
    VisualizationHelpers::createRollOutsMarker(roll_outs_, roll_out_marker_array);
    roll_outs_rviz_pub_.publish(roll_out_marker_array);

    // Visualize weighted roll-outs
    visualization_msgs::MarkerArray weighted_roll_out_marker_array;
    VisualizationHelpers::createWeightedRollOutsMarker(roll_outs_, rollout_costs_, min_index_, weighted_roll_out_marker_array);
    weighted_trajectories_rviz_pub_.publish(weighted_roll_out_marker_array);

    // visualize selected path
    nav_msgs::Path selected_path_marker;
    VisualizationHelpers::createSelectedPathMarker(selected_path_, selected_path_marker);
    selected_path_rviz_pub_.publish(selected_path_marker);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "karcher_local_planner_node");
    KarcherLocalPlannerNode karcher_local_planner_obj;  
    ros::spin();
    return 0;
}
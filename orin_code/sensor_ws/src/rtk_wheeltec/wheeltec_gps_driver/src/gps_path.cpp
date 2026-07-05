// #include <ros/ros.h>
// #include <sensor_msgs/NavSatFix.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <nav_msgs/Path.h>
// #include <math.h>
// #include <tf2_ros/transform_broadcaster.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #include <visualization_msgs/Marker.h>

// #include <Eigen/Dense>

// struct my_pose
// {
//     double latitude;
//     double longitude;
//     double altitude;
// };

// double rad(double d) 
// {
// 	return d * 3.1415926 / 180.0;
// }


// Eigen::Vector3f QuaternionToEuler(const Eigen::Quaternionf& q){
//     Eigen::Vector3f euler;
//     euler = q.toRotationMatrix().eulerAngles(0, 1, 2);
//     return euler;
// }

// static double EARTH_RADIUS = 6378.137;//地球半径
// ros::Publisher state_pub_;
// nav_msgs::Path ros_path_;

// bool init;
// my_pose init_pose;
// Eigen::Vector3d init_abs_heading;


// void publishTFFrames(const geometry_msgs::PoseStamped::ConstPtr& gps_msg_ptr, const geometry_msgs::PoseStamped& current_position) {
//     static tf2_ros::TransformBroadcaster tf_broadcaster;

//     // 发布GPS轨迹原点的TF坐标
//     geometry_msgs::TransformStamped init_tf;
//     init_tf.header.stamp = ros::Time::now();
//     init_tf.header.frame_id = "path"; // 假设GPS轨迹原点位于world坐标系
//     init_tf.child_frame_id = "gps_origin";
//     init_tf.transform.translation.x = 0.0;
//     init_tf.transform.translation.y = 0.0;
//     init_tf.transform.translation.z = 0.0;
//     tf2::Quaternion q;
//     q.setRPY(0, 0, 0);
//     init_tf.transform.rotation = tf2::toMsg(q);
//     tf_broadcaster.sendTransform(init_tf);

//     // 发布当前轨迹位置的TF坐标
//     geometry_msgs::TransformStamped current_tf;
//     current_tf.header.stamp = ros::Time::now();
//     current_tf.header.frame_id = "path"; // 假设当前轨迹位置位于world坐标系
//     current_tf.child_frame_id = "current_path_position";
//     current_tf.transform.translation.x = current_position.pose.position.x;
//     current_tf.transform.translation.y = current_position.pose.position.y;
//     current_tf.transform.translation.z = current_position.pose.position.z;


//     // addec by zewen
//     Eigen::Quaternionf curr_q(
//         current_position.pose.orientation.w,
//         current_position.pose.orientation.x,
//         current_position.pose.orientation.y,
//         current_position.pose.orientation.z);
//     Eigen::Vector3f curr_euler = QuaternionToEuler(curr_q);

//     tf2::Quaternion q_relative;
//     q_relative.setRPY(0, 0, curr_euler[2] - init_abs_heading[2]); // only use the yaw angle difference


//     // current_tf.transform.rotation = current_position.pose.orientation;
//     // q.setRPY(0, 0, 0); // 设置姿态为单位四元数
//     current_tf.transform.rotation = tf2::toMsg(q_relative); // changed by zewen
//     tf_broadcaster.sendTransform(current_tf);
// }

// void gpsCallback(const geometry_msgs::PoseStamped::ConstPtr& gps_msg_ptr)
// {
// 	if(!init)
//     {
//         init_pose.latitude = gps_msg_ptr->..pose.position.x;
//         init_pose.longitude = gps_msg_ptr->pose.position.y;
//         init_pose.altitude = gps_msg_ptr->pose.position.z;

//         // added by zewen
//         Eigen::Quaternionf q(
//             gps_msg_ptr->pose.orientation.w,
//             gps_msg_ptr->pose.orientation.x,
//             gps_msg_ptr->pose.orientation.y,
//             gps_msg_ptr->pose.orientation.z);

//         // added by zewen
//         init_abs_heading = QuaternionToEuler(q).cast<double>();
    
//         init = true;
//     }

// 	else
//     {
//     //计算相对位置

//         double radLat1 ,radLat2, radLong1,radLong2,delta_lat,delta_long,x,y;
// 		radLat1 = rad(init_pose.latitude);
//         radLong1 = rad(init_pose.longitude);
// 		radLat2 = rad(gps_msg_ptr->pose.position.x); // changed by zewen
// 		radLong2 = rad(gps_msg_ptr->pose.position.y); // changed by zewen
//         //计算x
// 		delta_lat = radLat2 - radLat1;
//         delta_long = 0;
// 		if(delta_lat>0)
// 			x = -2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat1 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ));
// 		else
// 			x = 2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat1 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ));
//         x = x*EARTH_RADIUS*1000;

//         //计算y
// 		delta_lat = 0;
//         delta_long = radLong2  - radLong1;
// 		if(delta_long>0)
// 			y = 2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat2 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ) );
// 		else
// 			y = -2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat2 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ) );
//         y = y*EARTH_RADIUS*1000;

//         //计算z
//         double z = gps_msg_ptr->pose.position.z - init_pose.altitude; // changed by zewen

//         //发布轨迹

//         // 更新当前位置
//         geometry_msgs::PoseStamped current_position;
//         current_position.header.frame_id = "path";
//         current_position.header.stamp = ros::Time::now();
//         current_position.pose.position.x = x;
//         current_position.pose.position.y = y;
//         current_position.pose.position.z = z;

//         // added by zewen
//         current_position.pose.orientation.x = gps_msg_ptr->pose.orientation.x;
//         current_position.pose.orientation.y = gps_msg_ptr->pose.orientation.y;
//         current_position.pose.orientation.z = gps_msg_ptr->pose.orientation.z;
//         current_position.pose.orientation.w = gps_msg_ptr->pose.orientation.w;

//         publishTFFrames(gps_msg_ptr, current_position);
//         ros_path_.header.frame_id = "path";
//         ros_path_.header.stamp = ros::Time::now();  

//         geometry_msgs::PoseStamped pose;
//         pose.header = ros_path_.header;
//         pose.pose.position.x = x;
//         pose.pose.position.y = y;
//         pose.pose.position.z = z;

//         ros_path_.poses.push_back(pose);

//         ROS_INFO("( x:%0.6f ,y:%0.6f ,z:%0.6f)",x ,y ,z );

//         state_pub_.publish(ros_path_);
//     }
// }

// int main(int argc,char **argv)
// {
//     init = false;
//     ros::init(argc,argv,"gps_path_node");
//     ros::NodeHandle n;
//     ros::NodeHandle private_nh("~"); 
//     std::string topic_name;
    
//     // private_nh.param<std::string>("/gps/fix", topic_name, "/gps/fix");
//     private_nh.param<std::string>("/gps/pose",topic_name,"/gps/pose");

//     ros::Subscriber pose_sub=n.subscribe(topic_name,10,gpsCallback);
//     state_pub_ = n.advertise<nav_msgs::Path>("gps_path", 10);
//     ros::spin();
//     return 0;
// }


#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <math.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <visualization_msgs/Marker.h>

#include <Eigen/Dense>

double EARTH_RADIUS = 6378137.0; // 地球半径，单位：米

class GPSPoseNode{
public:
    GPSPoseNode(ros::NodeHandle private_nh){
        init_lla = false;
        init_heading = false;
        init_frame_flag = false;
        
        private_nh.param<std::string>("gps_fix_topic", topic_name_1, "/gps/fix");
        private_nh.param<std::string>("gps_pose_topic", topic_name_2, "/gps/pose");
        
        // 初始化当前位姿
        curr_abs_pose.latitude = 0.0;
        curr_abs_pose.longitude = 0.0;
        curr_abs_pose.altitude = 0.0;
        
        init_abs_pose.latitude = 0.0;
        init_abs_pose.longitude = 0.0;
        init_abs_pose.altitude = 0.0;
        
        curr_relative_pose.x_trans = 0.0;
        curr_relative_pose.y_trans = 0.0;
        curr_relative_pose.z_trans = 0.0;
        
        curr_euler = Eigen::Vector3f::Zero();
        init_abs_heading = Eigen::Vector3d::Zero();

        relative_yaw = 0.0;
        
        // 初始化时间戳
        last_fix_time_ = ros::Time(0);
        last_pose_time_ = ros::Time(0);
        has_fix_ = false;
        has_pose_ = false;
    }

    // ros subscriber
    ros::Subscriber fix_sub;
    ros::Subscriber pose_sub;

    // ros publisher
    ros::Publisher state_pub_;

    // init the topics' name
    std::string topic_name_1;
    std::string topic_name_2;

    // current abs lla
    struct curr_abs_pose{
        double latitude;
        double longitude;
        double altitude;
    } curr_abs_pose;
    
    // current abs heading
    Eigen::Vector3f curr_euler;

    // index for initialization
    bool init_lla;
    bool init_heading;
    
    // initial abs pose
    struct init_abs_pose{
        double latitude;
        double longitude;
        double altitude;
    } init_abs_pose;
    
    // initial abs heading
    Eigen::Vector3d init_abs_heading;

    // init frame
    bool init_frame_flag;
    geometry_msgs::TransformStamped init_tf;

    // current relative pose
    struct curr_relative_pose{
        double x_trans;
        double y_trans;
        double z_trans;
    } curr_relative_pose;
    
    // current relative heading
    tf2::Quaternion q_relative;

    double relative_yaw;

    // current frame
    geometry_msgs::TransformStamped curr_tf;

    // frame broadcaster
    tf2_ros::TransformBroadcaster tf_broadcaster_curr;
    tf2_ros::TransformBroadcaster tf_broadcaster_init;

    // trajectory message
    nav_msgs::Path ros_path_;

    // 时间同步相关变量
    ros::Time last_fix_time_, last_pose_time_;
    bool has_fix_, has_pose_;

    double rad(double d) {
        return d * M_PI / 180.0;
    }

    Eigen::Vector3f QuaternionToEuler(const Eigen::Quaternionf& q){
        Eigen::Vector3f euler;
        euler = q.toRotationMatrix().eulerAngles(0, 1, 2);
        return euler;
    }


    void checkTimeSync() {
        if (!has_fix_ || !has_pose_) return;
        
        // 检查时间同步（例如在0.1秒内）
        double time_diff = fabs((last_fix_time_ - last_pose_time_).toSec());
        if (time_diff > 0.1) {
            ROS_WARN_THROTTLE(1.0, "GPS fix and pose data out of sync: %.3f seconds", time_diff);
            return;
        }
    }

    void init_frame(){
        // init the TF frame
        init_tf.header.stamp = ros::Time::now();
        init_tf.header.frame_id = "gps_odom_world";
        init_tf.child_frame_id = "gps_odom_aligned";
        init_tf.transform.translation.x = 0.0;
        init_tf.transform.translation.y = 0.0;
        init_tf.transform.translation.z = 0.0;
        tf2::Quaternion q;
        // q.setRPY(0, 0, -init_abs_heading[2]-1.57079632679);
        q.setRPY(0, 0, 0);
        init_tf.transform.rotation = tf2::toMsg(q);

        init_frame_flag = true;
        tf_broadcaster_init.sendTransform(init_tf);
        ROS_INFO("GPS origin frame initialized");
    }

    void current_frame(){
        // current TF frame
        curr_tf.header.stamp = ros::Time::now();
        curr_tf.header.frame_id = "gps_odom_aligned";
        curr_tf.child_frame_id = "gps_odom_head";
        curr_tf.transform.translation.x = curr_relative_pose.x_trans;
        curr_tf.transform.translation.y = curr_relative_pose.y_trans;
        curr_tf.transform.translation.z = curr_relative_pose.z_trans;
        curr_tf.transform.rotation = tf2::toMsg(q_relative);
    }

    void relativeTranslation(){
        // 使用Haversine公式计算大圆距离
        double lat1 = rad(init_abs_pose.latitude);
        double lon1 = rad(init_abs_pose.longitude);
        double lat2 = rad(curr_abs_pose.latitude);
        double lon2 = rad(curr_abs_pose.longitude);
        
        double dLat = lat2 - lat1;
        double dLon = lon2 - lon1;
        
        // Haversine公式
        double a = sin(dLat/2) * sin(dLat/2) + 
                  cos(lat1) * cos(lat2) * 
                  sin(dLon/2) * sin(dLon/2);
        double c = 2 * atan2(sqrt(a), sqrt(1-a));
        double distance = EARTH_RADIUS * c;
        
        // 计算方位角（从北向顺时针）
        double y = sin(dLon) * cos(lat2);
        double x = cos(lat1) * sin(lat2) - 
                  sin(lat1) * cos(lat2) * cos(dLon);
        double bearing = atan2(y, x);
        
        //转换为局部坐标系 (ENU: East-North-Up)
        // curr_relative_pose.x_trans = distance * sin(bearing);  // East
        // curr_relative_pose.y_trans = distance * cos(bearing);  // North
        curr_relative_pose.x_trans = - distance * cos(init_abs_heading[2] - bearing);  // East
        curr_relative_pose.y_trans = - distance * sin(init_abs_heading[2] - bearing);  // North
        curr_relative_pose.z_trans = curr_abs_pose.altitude - init_abs_pose.altitude;  // Up
    }

    void relativeYaw(){
        // 计算相对偏航角 (绕Z轴旋转)
        relative_yaw = init_abs_heading[2] - curr_euler[2];
        // relative_yaw = init_abs_heading[2] - curr_euler[2];
        q_relative.setRPY(0, 0, relative_yaw);
    }

    void pathpub(){
        ros_path_.header.frame_id = "gps_odom_aligned";
        ros_path_.header.stamp = ros::Time::now();  

        geometry_msgs::PoseStamped pose;
        pose.header = ros_path_.header;
        pose.pose.position.x = curr_relative_pose.x_trans;
        pose.pose.position.y = curr_relative_pose.y_trans;
        pose.pose.position.z = curr_relative_pose.z_trans;
        tf2::Quaternion tf2_q;
        tf2_q.setRPY(0, 0, 0);
        pose.pose.orientation = tf2::toMsg(tf2_q);

        ros_path_.poses.push_back(pose);

        ROS_INFO_THROTTLE(1.0, "Relative pose - X: %0.3fm, Y: %0.3fm, Z: %0.3fm", 
                curr_relative_pose.x_trans,
                curr_relative_pose.y_trans, 
                curr_relative_pose.z_trans);

        state_pub_.publish(ros_path_);
    }

    void fixCallback(const sensor_msgs::NavSatFixConstPtr& fix_msg_ptr){
        // 检查数据有效性
        if (fix_msg_ptr->status.status < sensor_msgs::NavSatStatus::STATUS_FIX) {
            ROS_WARN_THROTTLE(1.0, "GPS fix not available");
            return;
        }
        
        if (!init_lla) {
            init_abs_pose.latitude = fix_msg_ptr->latitude;
            init_abs_pose.longitude = fix_msg_ptr->longitude;
            init_abs_pose.altitude = fix_msg_ptr->altitude;
            init_lla = true;
            ROS_INFO("Initial GPS position set: lat=%.6f, lon=%.6f, alt=%.3f", 
                     init_abs_pose.latitude, init_abs_pose.longitude, init_abs_pose.altitude);
        }
        
        curr_abs_pose.latitude = fix_msg_ptr->latitude;
        curr_abs_pose.longitude = fix_msg_ptr->longitude;
        curr_abs_pose.altitude = fix_msg_ptr->altitude;
        
        last_fix_time_ = fix_msg_ptr->header.stamp;
        has_fix_ = true;
        
        // 检查时间同步
        checkTimeSync();
    }

    void poseCallback(const geometry_msgs::PoseStampedConstPtr& heading_msg_ptr){
        if (!init_heading) {
            Eigen::Quaternionf q(
                heading_msg_ptr->pose.orientation.w,
                heading_msg_ptr->pose.orientation.x,
                heading_msg_ptr->pose.orientation.y,
                heading_msg_ptr->pose.orientation.z);
            init_abs_heading = QuaternionToEuler(q).cast<double>();
            init_heading = true;
            ROS_INFO("Initial heading set: yaw=%.3f radians", init_abs_heading[2]);
        }
        
        Eigen::Quaternionf q(
            heading_msg_ptr->pose.orientation.w,
            heading_msg_ptr->pose.orientation.x,
            heading_msg_ptr->pose.orientation.y,
            heading_msg_ptr->pose.orientation.z);
        curr_euler = QuaternionToEuler(q);
        
        last_pose_time_ = heading_msg_ptr->header.stamp;
        has_pose_ = true;
        
        // 检查时间同步
        checkTimeSync();
    }

    void initSubPub(ros::NodeHandle& n){
        fix_sub = n.subscribe(topic_name_1, 10, &GPSPoseNode::fixCallback, this);
        pose_sub = n.subscribe(topic_name_2, 10, &GPSPoseNode::poseCallback, this);
        state_pub_ = n.advertise<nav_msgs::Path>("gps_path", 10);
    }

    void processData(){
        if(!init_lla || !init_heading) {
            return;
        }
        
        if(!init_frame_flag){
            init_frame();
        }
        
        // 检查时间同步
        if (has_fix_ && has_pose_) {
            double time_diff = fabs((last_fix_time_ - last_pose_time_).toSec());
            if (time_diff > 0.5) {
                ROS_WARN_THROTTLE(1.0, "Skipping processing due to time sync issue: %.3f seconds", time_diff);
                return;
            }
        }
        // calculate relative yaw
        relativeYaw();
        
        // calculate relative translation
        relativeTranslation();

        // current frame
        current_frame();

        // publish TF frames
        tf_broadcaster_curr.sendTransform(curr_tf);

        // publish path
        pathpub();
    }

    void run(){
        ros::Rate rate(50); // 保持较高频率
        while(ros::ok()){
            ros::spinOnce();
            
            // 只有在两个数据都准备好时才处理
            if(init_lla && init_heading){
                processData();
            }
            
            rate.sleep();
        }
    }
};

int main(int argc, char **argv){
    ros::init(argc, argv, "gps_path_node");
    ros::NodeHandle n;
    ros::NodeHandle private_nh("~"); 

    GPSPoseNode gps_pose_node(private_nh);
    gps_pose_node.initSubPub(n);
    gps_pose_node.run();
    return 0;
}

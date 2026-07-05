#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/common/io.h>   // for pcl::concatenatePointCloud

class DualLidarMerger
{
public:
  DualLidarMerger(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : tf_buffer_(),
      tf_listener_(tf_buffer_),
      sub_helios_(nh, "helios_points", 5),
      sub_e1_(nh, "e1_points", 5),
      sync_(SyncPolicy(10), sub_helios_, sub_e1_)
  {
    pnh.param<std::string>("target_frame", target_frame_, "base_link");
    pub_merged_ = nh.advertise<sensor_msgs::PointCloud2>("merged_points", 1);

    sync_.registerCallback(boost::bind(&DualLidarMerger::callback, this, _1, _2));

    ROS_INFO("DualLidarMerger initialized. Target frame: %s", target_frame_.c_str());
  }

private:
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2,sensor_msgs::PointCloud2> SyncPolicy;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_helios_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_e1_;
  message_filters::Synchronizer<SyncPolicy> sync_;

  ros::Publisher pub_merged_;
  std::string target_frame_;

  void callback(const sensor_msgs::PointCloud2ConstPtr& helios_msg,
                const sensor_msgs::PointCloud2ConstPtr& e1_msg)
  {
    try
    {
      // ---- Transform both clouds into target_frame_ (e.g. base_link) ----
      sensor_msgs::PointCloud2 helios_tf, e1_tf;

      geometry_msgs::TransformStamped tf_helios =
          tf_buffer_.lookupTransform(
              target_frame_,                // target
              helios_msg->header.frame_id,  // source: "helios"
              helios_msg->header.stamp,
              ros::Duration(0.05));

      geometry_msgs::TransformStamped tf_e1 =
          tf_buffer_.lookupTransform(
              target_frame_,              // target
              e1_msg->header.frame_id,    // source: "e1"
              e1_msg->header.stamp,
              ros::Duration(0.05));

      tf2::doTransform(*helios_msg, helios_tf, tf_helios);
      tf2::doTransform(*e1_msg, e1_tf, tf_e1);

      // ---- Convert to PCL and concatenate ----
      pcl::PCLPointCloud2 pcl_helios, pcl_e1, pcl_out;
      pcl_conversions::toPCL(helios_tf, pcl_helios);
      pcl_conversions::toPCL(e1_tf, pcl_e1);

      pcl::concatenatePointCloud(pcl_helios, pcl_e1, pcl_out);

      // ---- Convert back to ROS message ----
      sensor_msgs::PointCloud2 out_msg;
      pcl_conversions::fromPCL(pcl_out, out_msg);
      out_msg.header.frame_id = target_frame_;
      // Use one of the input timestamps (or ros::Time::now())
      out_msg.header.stamp = helios_msg->header.stamp;

      pub_merged_.publish(out_msg);
    }
    catch (const tf2::TransformException& ex)
    {
      ROS_WARN_STREAM_THROTTLE(1.0, "TF transform failed in DualLidarMerger: " << ex.what());
    }
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dual_lidar_merger");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  DualLidarMerger node(nh, pnh);

  ros::spin();
  return 0;
}

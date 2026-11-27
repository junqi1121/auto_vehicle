#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Dense>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

class DualLidarMerger
{
  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::PointCloud2, sensor_msgs::PointCloud2> SyncPolicy;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_helios_, sub_e1_;
  message_filters::Synchronizer<SyncPolicy> sync_;
  ros::Publisher pub_merged_;
  std::string target_frame_;
  double tf_timeout_, max_stamp_skew_;

  struct XYZOffsets {
    int x=-1, y=-1, z=-1;
    bool valid() const { return x>=0 && y>=0 && z>=0; }
  };

  static std::string frame(std::string value)
  {
    while (!value.empty() && value.front()=='/') value.erase(0,1);
    return value;
  }

  bool layout(const sensor_msgs::PointCloud2& a, const sensor_msgs::PointCloud2& b,
              XYZOffsets& offsets) const
  {
    const uint16_t endian=1;
    const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
    if (a.point_step==0 || a.point_step!=b.point_step || a.fields.size()!=b.fields.size() ||
        a.is_bigendian!=host_big || b.is_bigendian!=host_big)
    {
      ROS_WARN_THROTTLE(2,"Merger: incompatible point layouts/endianness; skipping pair");
      return false;
    }
    for (std::size_t i=0; i<a.fields.size(); ++i)
    {
      const auto& fa=a.fields[i]; const auto& fb=b.fields[i];
      if (fa.name!=fb.name || fa.offset!=fb.offset || fa.datatype!=fb.datatype || fa.count!=fb.count)
      {
        ROS_WARN_THROTTLE(2,"Merger: field layout mismatch at %s; skipping pair",fa.name.c_str());
        return false;
      }
      if (fa.name=="x" || fa.name=="y" || fa.name=="z")
      {
        if (fa.datatype!=sensor_msgs::PointField::FLOAT32 || fa.count!=1 ||
            static_cast<uint64_t>(fa.offset)+sizeof(float)>a.point_step)
        {
          ROS_WARN_THROTTLE(2,"Merger: XYZ must be valid FLOAT32 fields");
          return false;
        }
        if (fa.name=="x") offsets.x=fa.offset;
        if (fa.name=="y") offsets.y=fa.offset;
        if (fa.name=="z") offsets.z=fa.offset;
      }
    }
    if (!offsets.valid())
    {
      ROS_WARN_THROTTLE(2,"Merger: missing XYZ fields");
      return false;
    }
    for (const auto* cloud : {&a,&b})
    {
      if (static_cast<uint64_t>(cloud->width)*cloud->point_step>cloud->row_step ||
          static_cast<uint64_t>(cloud->row_step)*cloud->height>cloud->data.size())
      {
        ROS_WARN_THROTTLE(2,"Merger: invalid cloud row stride/data length");
        return false;
      }
    }
    return true;
  }

  Eigen::Matrix4f sensorTransform(const sensor_msgs::PointCloud2& cloud)
  {
    const std::string source=frame(cloud.header.frame_id);
    if (source.empty()) throw std::runtime_error("input cloud has no frame_id");
    Eigen::Matrix4f result=Eigen::Matrix4f::Identity();
    if (source==target_frame_) return result;
    // Use the same calibration RViz uses for raw clouds, at each cloud's
    // timestamp. Never fall back to a separate hardcoded calibration.
    const auto transform=tf_buffer_.lookupTransform(
        target_frame_,source,cloud.header.stamp,ros::Duration(tf_timeout_));
    const auto& q=transform.transform.rotation;
    Eigen::Quaternionf rotation(q.w,q.x,q.y,q.z);
    if (!std::isfinite(rotation.squaredNorm()) || rotation.squaredNorm()<1e-12f)
      throw std::runtime_error("invalid TF rotation: "+source);
    rotation.normalize();
    result.block<3,3>(0,0)=rotation.toRotationMatrix();
    result(0,3)=transform.transform.translation.x;
    result(1,3)=transform.transform.translation.y;
    result(2,3)=transform.transform.translation.z;
    if (!result.allFinite()) throw std::runtime_error("nonfinite TF: "+source);
    return result;
  }

  void transformAndCopy(const sensor_msgs::PointCloud2& input, const Eigen::Matrix4f& transform,
                        const XYZOffsets& offsets, sensor_msgs::PointCloud2& output,
                        std::size_t start) const
  {
    // Respect organized-cloud row padding. memcpy avoids unaligned float
    // accesses and preserves intensity, ring, time, and all other fields.
    for (uint32_t row=0; row<input.height; ++row)
      for (uint32_t col=0; col<input.width; ++col)
      {
        const auto* source=input.data.data()+static_cast<std::size_t>(row)*input.row_step+
                           static_cast<std::size_t>(col)*input.point_step;
        auto* target=output.data.data()+(start+static_cast<std::size_t>(row)*input.width+col)*output.point_step;
        std::memcpy(target,source,input.point_step);
        float x,y,z;
        std::memcpy(&x,source+offsets.x,sizeof(float));
        std::memcpy(&y,source+offsets.y,sizeof(float));
        std::memcpy(&z,source+offsets.z,sizeof(float));
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z))
        {
          const Eigen::Vector4f p=transform*Eigen::Vector4f(x,y,z,1);
          x=p.x(); y=p.y(); z=p.z();
        }
        std::memcpy(target+offsets.x,&x,sizeof(float));
        std::memcpy(target+offsets.y,&y,sizeof(float));
        std::memcpy(target+offsets.z,&z,sizeof(float));
      }
  }

  void callback(const sensor_msgs::PointCloud2ConstPtr& helios,
                const sensor_msgs::PointCloud2ConstPtr& e1)
  {
    XYZOffsets offsets;
    if (!layout(*helios,*e1,offsets)) return;
    const uint64_t n1=static_cast<uint64_t>(helios->width)*helios->height;
    const uint64_t n2=static_cast<uint64_t>(e1->width)*e1->height;
    if (n1+n2>std::numeric_limits<uint32_t>::max()/helios->point_step)
    {
      ROS_WARN_THROTTLE(2,"Merger: point buffer exceeds PointCloud2 row size");
      return;
    }
    try
    {
      const Eigen::Matrix4f helios_transform=sensorTransform(*helios);
      const Eigen::Matrix4f e1_transform=sensorTransform(*e1);
      sensor_msgs::PointCloud2 output;
      output.header.frame_id=target_frame_;
      output.header.stamp=helios->header.stamp;
      output.fields=helios->fields;
      output.is_bigendian=helios->is_bigendian;
      output.point_step=helios->point_step;
      output.is_dense=helios->is_dense && e1->is_dense;
      output.height=1; output.width=n1+n2;
      output.row_step=output.width*output.point_step;
      output.data.resize(output.row_step);
      transformAndCopy(*helios,helios_transform,offsets,output,0);
      transformAndCopy(*e1,e1_transform,offsets,output,n1);
      pub_merged_.publish(output);
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(2,"Merger: TF unavailable/invalid; skipping pair: %s",e.what());
    }
  }

public:
  DualLidarMerger(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
    : tf_listener_(tf_buffer_), sub_helios_(nh,"helios_points",5),
      sub_e1_(nh,"e1_points",5), sync_(SyncPolicy(10),sub_helios_,sub_e1_)
  {
    private_nh.param<std::string>("target_frame",target_frame_,"base_link");
    private_nh.param("tf_timeout",tf_timeout_,0.05);
    private_nh.param("max_stamp_skew",max_stamp_skew_,0.1);
    target_frame_=frame(target_frame_);
    if (target_frame_.empty() || !std::isfinite(tf_timeout_) || tf_timeout_<=0 ||
        !std::isfinite(max_stamp_skew_) || max_stamp_skew_<=0)
      throw std::runtime_error("invalid merger frame/timing parameters");
    sync_.setMaxIntervalDuration(ros::Duration(max_stamp_skew_));
    pub_merged_=nh.advertise<sensor_msgs::PointCloud2>("merged_points",1);
    sync_.registerCallback(boost::bind(&DualLidarMerger::callback,this,_1,_2));
    ROS_INFO("DualLidarMerger: TF-based transforms into %s; maximum pair skew %.3f s",
             target_frame_.c_str(),max_stamp_skew_);
  }
};

int main(int argc,char** argv)
{
  ros::init(argc,argv,"dual_lidar_merger");
  ros::NodeHandle nh,private_nh("~");
  try { DualLidarMerger merger(nh,private_nh); ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL("Merger configuration: %s",e.what()); return 1; }
  return 0;
}

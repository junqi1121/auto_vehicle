#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <Eigen/Dense>
#include <string>
#include <cstring>  // memcpy

class DualLidarMerger
{
public:
  DualLidarMerger(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : sub_helios_(nh, "helios_points", 5),
      sub_e1_(nh, "e1_points", 5),
      sync_(SyncPolicy(10), sub_helios_, sub_e1_),
      offsets_initialized_(false)
  {
    pnh.param<std::string>("target_frame", target_frame_, "base_link");
    pub_merged_ = nh.advertise<sensor_msgs::PointCloud2>("merged_points", 1);

    // === base_link <- helios 外参 ===
    {

      // Eigen::Quaternionf q_helios(
      //     0.999772144628159f,          // w
      //    -0.012637806772997272f,       // x
      //    -0.0098230912393895f,         // y
      //    -0.014122731466774112f        // z
      // );

      Eigen::Quaternionf q_helios(
          0.9989579246568183f,          // w
         -0.03716330714311192f,       // x
         0.023004808225092516f,         // y
         -0.013142760975376123f        // z
      );

      Eigen::Matrix3f R = q_helios.toRotationMatrix();

      T_base_helios_ = Eigen::Matrix4f::Identity();
      T_base_helios_.block<3,3>(0,0) = R;
      T_base_helios_(0,3) = 1.84f;   // x
      T_base_helios_(1,3) = 0.125f;  // y
      T_base_helios_(2,3) = 2.11f;   // z
    }

    // === base_link <- e1 外参 ===
    {
      // Eigen::Quaternionf q_e1(
      //     0.9998875021093592f,   // w
      //     0.0f,                  // x
      //     0.01499943750632809f,  // y
      //     0.0f                   // z
      // );

      Eigen::Quaternionf q_e1(
          0.9987848093760331f,   // w
          -0.024974823539446456f,                  // x
          0.04247393032395726f,  // y
          0.0010620695318046265f                   // z
      );

      Eigen::Matrix3f R = q_e1.toRotationMatrix();

      T_base_e1_ = Eigen::Matrix4f::Identity();
      T_base_e1_.block<3,3>(0,0) = R;
      T_base_e1_(0,3) = 2.8f;    // x
      T_base_e1_(1,3) = 0.03f;   // y
      T_base_e1_(2,3) = 0.715f;  // z
    }

    sync_.registerCallback(boost::bind(&DualLidarMerger::callback, this, _1, _2));

    ROS_INFO("DualLidarMerger (Eigen-only) initialized. Target frame: %s",
             target_frame_.c_str());
  }

private:
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, sensor_msgs::PointCloud2> SyncPolicy;

  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_helios_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_e1_;
  message_filters::Synchronizer<SyncPolicy> sync_;

  ros::Publisher pub_merged_;
  std::string target_frame_;

  // base_link <- sensor
  Eigen::Matrix4f T_base_helios_;
  Eigen::Matrix4f T_base_e1_;

  struct XYZOffsets {
    int x = -1;
    int y = -1;
    int z = -1;
    bool valid() const { return x >= 0 && y >= 0 && z >= 0; }
  } xyz_offsets_;

  bool offsets_initialized_;

  bool initOffsetsFromCloud(const sensor_msgs::PointCloud2& cloud)
  {
    XYZOffsets tmp;
    for (const auto& f : cloud.fields)
    {
      if (f.name == "x") tmp.x = f.offset;
      else if (f.name == "y") tmp.y = f.offset;
      else if (f.name == "z") tmp.z = f.offset;
    }
    if (!tmp.valid())
    {
      ROS_ERROR("Failed to find x/y/z in PointCloud2 fields.");
      return false;
    }
    xyz_offsets_ = tmp;
    offsets_initialized_ = true;
    ROS_INFO("XYZ offsets: x=%d, y=%d, z=%d", xyz_offsets_.x, xyz_offsets_.y, xyz_offsets_.z);
    return true;
  }

  // 把 in 中的点用 T 变换后写入 out，从 start_point_index 开始
  void transformAndCopyCloud(const sensor_msgs::PointCloud2& in,
                             const Eigen::Matrix4f& T,
                             sensor_msgs::PointCloud2& out,
                             uint32_t start_point_index)
  {
    const uint32_t n             = in.width * in.height;
    const uint32_t in_point_step = in.point_step;
    const uint32_t out_step      = out.point_step;

    for (uint32_t i = 0; i < n; ++i)
    {
      const uint8_t* src = &in.data[i * in_point_step];
      uint8_t*       dst = &out.data[(start_point_index + i) * out_step];

      // 先拷贝整点（包含强度、ring 等其他字段）
      std::memcpy(dst, src, in_point_step);

      // 读出拷贝后的 x,y,z
      float x = *reinterpret_cast<float*>(dst + xyz_offsets_.x);
      float y = *reinterpret_cast<float*>(dst + xyz_offsets_.y);
      float z = *reinterpret_cast<float*>(dst + xyz_offsets_.z);

      Eigen::Vector4f p_in(x, y, z, 1.0f);
      Eigen::Vector4f p_out = T * p_in;

      // 写回新的坐标
      *reinterpret_cast<float*>(dst + xyz_offsets_.x) = p_out.x();
      *reinterpret_cast<float*>(dst + xyz_offsets_.y) = p_out.y();
      *reinterpret_cast<float*>(dst + xyz_offsets_.z) = p_out.z();
    }
  }

  void callback(const sensor_msgs::PointCloud2ConstPtr& helios_msg,
                const sensor_msgs::PointCloud2ConstPtr& e1_msg)
  {
    // 第一次回调时解析 x/y/z offset
    if (!offsets_initialized_)
    {
      if (!initOffsetsFromCloud(*helios_msg))
      {
        ROS_ERROR_THROTTLE(1.0, "Cannot init XYZ offsets, skip this frame.");
        return;
      }
    }

    // 检查 layout 一致性（避免乱合并）
    if (helios_msg->point_step != e1_msg->point_step ||
        helios_msg->fields.size() != e1_msg->fields.size())
    {
      ROS_WARN_THROTTLE(1.0, "PointCloud2 layouts differ, cannot merge safely.");
      return;
    }
    for (size_t i = 0; i < helios_msg->fields.size(); ++i)
    {
      const auto& fa = helios_msg->fields[i];
      const auto& fb = e1_msg->fields[i];
      if (fa.name != fb.name || fa.datatype != fb.datatype || fa.offset != fb.offset)
      {
        ROS_WARN_THROTTLE(1.0, "Field[%zu] mismatch (%s vs %s), cannot merge safely.",
                          i, fa.name.c_str(), fb.name.c_str());
        return;
      }
    }

    const uint32_t n1 = helios_msg->width * helios_msg->height;
    const uint32_t n2 = e1_msg->width     * e1_msg->height;

    // 准备输出 cloud
    sensor_msgs::PointCloud2 out;
    out.header.frame_id = target_frame_;               // "base_link"
    out.header.stamp    = helios_msg->header.stamp;    // 或 std::max(...)

    out.fields       = helios_msg->fields;
    out.is_bigendian = helios_msg->is_bigendian;
    out.point_step   = helios_msg->point_step;
    out.is_dense     = helios_msg->is_dense && e1_msg->is_dense;

    out.height   = 1;
    out.width    = n1 + n2;
    out.row_step = out.point_step * out.width;
    out.data.resize(static_cast<size_t>(out.point_step) * out.width);

    // helios → base_link
    transformAndCopyCloud(*helios_msg, T_base_helios_, out, 0);
    // e1 → base_link
    transformAndCopyCloud(*e1_msg, T_base_e1_, out, n1);

    pub_merged_.publish(out);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dual_lidar_merger_eigen_only");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  DualLidarMerger node(nh, pnh);

  ros::spin();
  return 0;
}


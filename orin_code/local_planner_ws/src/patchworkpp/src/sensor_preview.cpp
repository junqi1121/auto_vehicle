// Live ROS1 adapter for a raw LiDAR or a merged, base-frame cloud.
// Each instance has independent parameters, radial zones, and adaptive state.
// Publishes classified clouds for the existing perception pipeline.
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <patchworkpp/ClassifiedCloud.h>
#include <std_msgs/String.h>
#include <pcl_conversions/pcl_conversions.h>
#include <patchworkpp/patchworkpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <vector>

class SensorPreview {
  using Clock=std::chrono::steady_clock;
  ros::NodeHandle nh_, private_{"~"};
  ros::Subscriber subscriber_;
  ros::Publisher ground_pub_, nonground_pub_, frame_pub_, status_pub_;
  std::unique_ptr<PatchWorkpp<pcl::PointXYZI>> segmenter_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_{tf_};
  std::string expected_frame_;
  std::string sensor_frame_;
  bool sensor_centered_=false;
  double coverage_min_=0.5, coverage_max_=30.0, tf_wait_=0.05;
  tf2::Vector3 sensor_origin_;
  double max_rate_;
  double processing_z_offset_=0;
  bool self_filter_enabled_=false;
  double self_min_x_, self_max_x_, self_min_y_, self_max_y_;
  bool near_ground_override_enabled_=false;
  double near_ground_min_x_, near_ground_max_x_, near_ground_min_y_, near_ground_max_y_;
  double near_ground_height_, input_ground_z_;
  std::vector<int> force_ground_ring_ids_;
  struct PointKey {
    float x,y,z;
    bool operator==(const PointKey& other) const {
      return x==other.x && y==other.y && z==other.z;
    }
  };
  struct PointHash {
    std::size_t operator()(const PointKey& p) const {
      const std::hash<float> hash;
      return hash(p.x) ^ (hash(p.y)<<1) ^ (hash(p.z)<<2);
    }
  };
  Clock::time_point next_due_{}, stats_started_{Clock::now()};
  std_msgs::Header current_header_;
  std::size_t rate_drops_=0, received_frames_=0, processed_frames_=0, invalid_frames_=0;

  static std::string frame(std::string name) {
    while (!name.empty() && name.front()=='/') name.erase(0,1);
    return name;
  }
  bool compatible(const sensor_msgs::PointCloud2& message) const {
    const uint16_t endian=1;
    const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
    if (message.point_step==0 || message.is_bigendian!=host_big ||
        static_cast<uint64_t>(message.width)*message.point_step>message.row_step ||
        static_cast<uint64_t>(message.row_step)*message.height>message.data.size()) return false;
    for (const std::string name:{"x","y","z","intensity"}) {
      bool found=false;
      for (const auto& field:message.fields)
        if (field.name==name && field.datatype==sensor_msgs::PointField::FLOAT32 &&
            field.count==1 && static_cast<uint64_t>(field.offset)+4<=message.point_step) found=true;
      if (!found) return false;
    }
    return true;
  }
  void publishClasses(const pcl::PointCloud<pcl::PointXYZI>& ground,
                      const pcl::PointCloud<pcl::PointXYZI>& nonground,
                      const std_msgs::Header& header) {
    const bool atomic=frame_pub_.getNumSubscribers()>0;
    const bool ground_view=ground_pub_.getNumSubscribers()>0;
    const bool nonground_view=nonground_pub_.getNumSubscribers()>0;
    if (!atomic && !ground_view && !nonground_view) return;
    patchworkpp::ClassifiedCloud message;
    message.header=header; message.valid=true;
    if (atomic || ground_view) {
      pcl::toROSMsg(ground,message.ground); message.ground.header=header;
    }
    if (atomic || nonground_view) {
      pcl::toROSMsg(nonground,message.nonground); message.nonground.header=header;
    }
    // Atomic transport to fusion; preserve the existing PointCloud2 RViz APIs.
    if (atomic) frame_pub_.publish(message);
    if (ground_view) ground_pub_.publish(message.ground);
    if (nonground_view) nonground_pub_.publish(message.nonground);
  }
  void error(const std::string& reason) {
    ++invalid_frames_;
    patchworkpp::ClassifiedCloud invalid;
    invalid.header=current_header_;
    if (sensor_centered_) invalid.header.frame_id="base_link";
    invalid.valid=false; invalid.error=reason;
    frame_pub_.publish(invalid);
    std_msgs::String status; status.data="PREVIEW INVALID: "+reason;
    status_pub_.publish(status);
    ROS_WARN_THROTTLE(2,"Patchwork++ preview: %s",reason.c_str());
  }
  void callback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    const auto begin=Clock::now();
    ++received_frames_;
    const double period_seconds=1.0/max_rate_;
    const auto period=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(period_seconds));
    const auto jitter=std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(std::min(0.010,period_seconds*0.10)));
    // Advance a scheduled deadline, not the previous callback arrival time.
    // Small arrival jitter must not turn a nominal 10 Hz input into 5 Hz.
    if (next_due_!=Clock::time_point{} && begin+jitter<next_due_) {
      ++rate_drops_; return;
    }
    if (next_due_==Clock::time_point{} || begin>=next_due_+period)
      next_due_=begin+period; // Resume without a burst after a long pause.
    else next_due_+=period;
    current_header_=message->header;
    const std::string source_frame=sensor_centered_ ? sensor_frame_ : expected_frame_;
    if (frame(message->header.frame_id)!=source_frame) {
      error("expected frame "+source_frame+", received "+message->header.frame_id); return;
    }
    if (!compatible(*message)) { error("invalid cloud layout; expected FLOAT32 XYZ/intensity"); return; }
    try {
      pcl::PointCloud<pcl::PointXYZI> input,ground,nonground,forced_ring_candidates;
      pcl::fromROSMsg(*message,input);
      const auto original=input.size();
      if (!force_ground_ring_ids_.empty()) {
        const sensor_msgs::PointField* ring_field=nullptr;
        for (const auto& field:message->fields)
          if (field.name=="ring" && field.datatype==sensor_msgs::PointField::UINT16 &&
              field.count==1 && static_cast<uint64_t>(field.offset)+2<=message->point_step)
            ring_field=&field;
        if (!ring_field) throw std::runtime_error("forced ground rings require a UINT16 ring field");
        // Preserve channel identity before converting/filtering discards it.
        // Keep these points in input as well, so plane fitting stays unchanged.
        for (uint32_t row=0;row<message->height;++row) {
          for (uint32_t column=0;column<message->width;++column) {
            uint16_t ring;
            const auto offset=static_cast<std::size_t>(row)*message->row_step+
                              static_cast<std::size_t>(column)*message->point_step+ring_field->offset;
            std::memcpy(&ring,message->data.data()+offset,sizeof(ring));
            if (std::find(force_ground_ring_ids_.begin(),force_ground_ring_ids_.end(),ring)==
                force_ground_ring_ids_.end()) continue;
            const auto& p=input[static_cast<std::size_t>(row)*message->width+column];
            if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
              forced_ring_candidates.push_back(p);
          }
        }
      }
      input.erase(std::remove_if(input.begin(),input.end(),[](const pcl::PointXYZI& p) {
        return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
      }),input.end());
      const auto finite_count=input.size();
      if (input.empty()) { error("no finite points"); return; }
      if (sensor_centered_) {
        const double age=(ros::Time::now()-message->header.stamp).toSec();
        if (message->header.stamp.isZero() || age < -0.1 || age > 1.0)
          throw std::runtime_error("sensor cloud stamp is zero/stale/future");
        const auto transform=tf_.lookupTransform("base_link",sensor_frame_,message->header.stamp,
                                                ros::Duration(tf_wait_));
        tf2::Transform to_base;
        tf2::fromMsg(transform.transform,to_base);
        auto rotation=to_base.getRotation();
        const auto origin=to_base.getOrigin();
        if (!std::isfinite(rotation.length2()) || rotation.length2()<1e-12 ||
            !std::isfinite(origin.x()) || !std::isfinite(origin.y()) || !std::isfinite(origin.z()))
          throw std::runtime_error("invalid sensor mounting TF");
        rotation.normalize(); to_base.setRotation(rotation);
        const double height=origin.z()-input_ground_z_;
        if (!std::isfinite(height) || height<=0)
          throw std::runtime_error("sensor origin must be above configured ground Z");
        if (!segmenter_ || (origin-sensor_origin_).length()>0.001) {
          sensor_origin_=origin;
          // Keep each sensor's polar zones at its OWN origin, with axes aligned
          // to base_link after correcting mounting roll/pitch. Cover the full
          // existing base-centred crop, including the far side of the sensor.
          private_.setParam("sensor_height",height);
          private_.setParam("min_r",0.01);
          private_.setParam("max_r",coverage_max_+std::hypot(origin.x(),origin.y())+0.1);
          segmenter_.reset(new PatchWorkpp<pcl::PointXYZI>(&private_));
        }
        const auto transform_cloud=[&to_base](pcl::PointCloud<pcl::PointXYZI>& cloud) {
          for (auto& p:cloud) {
            const auto base=to_base*tf2::Vector3(p.x,p.y,p.z);
            p.x=base.x(); p.y=base.y(); p.z=base.z();
          }
        };
        transform_cloud(input); transform_cloud(forced_ring_candidates);
        input.erase(std::remove_if(input.begin(),input.end(),[this](const pcl::PointXYZI& p) {
          const double r=std::hypot(p.x,p.y);
          return r<=coverage_min_ || r>coverage_max_;
        }),input.end());
      }
      if (self_filter_enabled_) {
        // A vertical exclusion prism in the incoming base_link coordinates:
        // remove EVERY point in this XY rectangle, without any Z limits.
        input.erase(std::remove_if(input.begin(),input.end(),[this](const pcl::PointXYZI& p) {
          return p.x>=self_min_x_ && p.x<=self_max_x_ &&
                 p.y>=self_min_y_ && p.y<=self_max_y_;
        }),input.end());
      }
      const auto self_masked=finite_count-input.size();
      const auto shift_to_processing=[this](pcl::PointCloud<pcl::PointXYZI>& cloud) {
        for (auto& p:cloud) {
          if (!std::isfinite(p.intensity)) p.intensity=0;
          if (sensor_centered_) {
            p.x-=sensor_origin_.x(); p.y-=sensor_origin_.y(); p.z-=sensor_origin_.z();
          } else p.z+=processing_z_offset_;
        }
      };
      shift_to_processing(input); shift_to_processing(forced_ring_candidates);
      input.width=input.size(); input.height=1; input.is_dense=true;
      double algorithm_time=0;
      // All-self input legitimately yields empty classified outputs; do not
      // feed an empty cloud to the plane fitter or retain old obstacle points.
      if (!input.empty()) segmenter_->estimate_ground(input,ground,nonground,algorithm_time);
      std::size_t forced_ring_reclassified=0;
      if (!force_ground_ring_ids_.empty()) {
        // Match exact processing coordinates copied through Patchwork++; this
        // avoids rounding differences from restoring base_link coordinates.
        std::unordered_set<PointKey,PointHash> forced_points;
        forced_points.reserve(forced_ring_candidates.size());
        for (const auto& p:forced_ring_candidates) forced_points.insert({p.x,p.y,p.z});
        nonground.erase(std::remove_if(nonground.begin(),nonground.end(),
          [&ground,&forced_points,&forced_ring_reclassified](const pcl::PointXYZI& p) {
            if (forced_points.count({p.x,p.y,p.z})==0) return false;
            ground.push_back(p); ++forced_ring_reclassified; return true;
          }),nonground.end());
      }
      // Patchwork++ expects the origin above the road. Merged base_link input
      // uses a virtual origin; undo that translation on both output classes.
      const auto restore=[this](pcl::PointCloud<pcl::PointXYZI>& cloud) {
        for (auto& p:cloud) {
          if (sensor_centered_) {
            p.x+=sensor_origin_.x(); p.y+=sensor_origin_.y(); p.z+=sensor_origin_.z();
          } else p.z-=processing_z_offset_;
        }
      };
      restore(ground); restore(nonground);
      std::size_t near_ground_reclassified=0;
      if (near_ground_override_enabled_) {
        // Evaluate restored base_link coordinates, AFTER the full-height self mask.
        // Move only non-ground points: keep every surviving point in one class.
        nonground.erase(std::remove_if(nonground.begin(),nonground.end(),
          [this,&ground,&near_ground_reclassified](const pcl::PointXYZI& p) {
            if (p.x>=near_ground_min_x_ && p.x<=near_ground_max_x_ &&
                p.y>=near_ground_min_y_ && p.y<=near_ground_max_y_ &&
                std::abs(static_cast<double>(p.z)-input_ground_z_)<=near_ground_height_) {
              ground.push_back(p); ++near_ground_reclassified; return true;
            }
            return false;
          }),nonground.end());
      }
      auto header=message->header;
      if (sensor_centered_) header.frame_id="base_link";
      publishClasses(ground,nonground,header);
      ++processed_frames_;
      const double seconds=std::max(1e-6,std::chrono::duration<double>(Clock::now()-stats_started_).count());
      const double elapsed=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
      std::ostringstream text;
      text<<"PREVIEW ONLY; frame="<<message->header.frame_id<<"; input="<<original
          <<"; finite="<<finite_count<<"; self_masked="<<self_masked
          <<"; near_ground_override="<<near_ground_override_enabled_
          <<"; near_ground_reclassified="<<near_ground_reclassified
          <<"; forced_ground_ring_ids=";
      for (const auto id:force_ground_ring_ids_) text<<id<<",";
      text<<"; forced_ring_reclassified="<<forced_ring_reclassified
          <<"; ground="<<ground.size()
          <<"; nonground="<<nonground.size()<<"; processing_ms="<<elapsed
          <<"; rate_drops="<<rate_drops_<<"; intentional_rate_skips="<<rate_drops_
          <<"; received_frames="<<received_frames_<<"; processed_frames="<<processed_frames_
          <<"; invalid_frames="<<invalid_frames_
          <<"; received_hz="<<received_frames_/seconds<<"; processed_hz="<<processed_frames_/seconds
          <<"; rate_cap_hz="<<max_rate_<<"; transport=atomic_classification"
          <<"; processing_z_offset="<<processing_z_offset_;
      std_msgs::String status; status.data=text.str(); status_pub_.publish(status);
      ROS_INFO_THROTTLE(5,"Patchwork++ %s: ground=%zu nonground=%zu, %.1f ms",
                        expected_frame_.c_str(),ground.size(),nonground.size(),elapsed);
    } catch (const std::exception& exception) { error(exception.what()); }
  }
public:
  SensorPreview() {
    std::string topic;
    private_.param<std::string>("cloud_topic",topic,"/helios_points");
    private_.param<std::string>("expected_frame",expected_frame_,"helios");
    private_.param("sensor_centered",sensor_centered_,false);
    private_.param<std::string>("sensor_frame",sensor_frame_,"helios");
    private_.param("coverage_min_r",coverage_min_,0.5);
    private_.param("coverage_max_r",coverage_max_,30.0);
    private_.param("tf_wait",tf_wait_,0.05);
    private_.param("max_rate",max_rate_,10.0);
    private_.param("self_filter_enabled",self_filter_enabled_,false);
    private_.param("self_min_x",self_min_x_,-1.2); private_.param("self_max_x",self_max_x_,2.8);
    private_.param("self_min_y",self_min_y_,-0.9); private_.param("self_max_y",self_max_y_,0.9);
    private_.param("near_ground_override_enabled",near_ground_override_enabled_,false);
    private_.param("near_ground_min_x",near_ground_min_x_,2.8);
    private_.param("near_ground_max_x",near_ground_max_x_,5.0);
    private_.param("near_ground_min_y",near_ground_min_y_,-1.35);
    private_.param("near_ground_max_y",near_ground_max_y_,1.35);
    private_.param("near_ground_height",near_ground_height_,0.25);
    if (private_.hasParam("force_ground_ring_ids") &&
        !private_.getParam("force_ground_ring_ids",force_ground_ring_ids_))
      throw std::runtime_error("force_ground_ring_ids must be an integer list");
    if (std::any_of(force_ground_ring_ids_.begin(),force_ground_ring_ids_.end(),
                    [](int id) { return id<0 || id>65535; }))
      throw std::runtime_error("force_ground_ring_ids entries must be UINT16 ring IDs");
    double virtual_height;
    private_.param("virtual_sensor_height",virtual_height,0.0);
    private_.param("input_ground_z",input_ground_z_,0.0);
    expected_frame_=frame(expected_frame_);
    sensor_frame_=frame(sensor_frame_);
    if (sensor_centered_ && (expected_frame_!="base_link" || sensor_frame_.empty() ||
        !std::isfinite(coverage_min_) || !std::isfinite(coverage_max_) ||
        coverage_min_<0 || coverage_max_<=coverage_min_ ||
        !std::isfinite(tf_wait_) || tf_wait_<0 || tf_wait_>0.2))
      throw std::runtime_error("invalid sensor-centred segmentation configuration");
    if (expected_frame_.empty() || !std::isfinite(max_rate_) || max_rate_<=0 || max_rate_>30)
      throw std::runtime_error("invalid preview frame/rate");
    if (self_filter_enabled_ && (expected_frame_!="base_link" ||
        !std::isfinite(self_min_x_) || !std::isfinite(self_max_x_) ||
        !std::isfinite(self_min_y_) || !std::isfinite(self_max_y_) ||
        self_min_x_>=self_max_x_ || self_min_y_>=self_max_y_))
      throw std::runtime_error("invalid base_link vehicle-return mask");
    if (near_ground_override_enabled_ && (expected_frame_!="base_link" ||
        !std::isfinite(near_ground_min_x_) || !std::isfinite(near_ground_max_x_) ||
        !std::isfinite(near_ground_min_y_) || !std::isfinite(near_ground_max_y_) ||
        !std::isfinite(near_ground_height_) || near_ground_height_<=0 ||
        near_ground_min_x_>=near_ground_max_x_ || near_ground_min_y_>=near_ground_max_y_))
      throw std::runtime_error("invalid base_link near-ground override");
    if (!std::isfinite(virtual_height) || virtual_height<0 || !std::isfinite(input_ground_z_))
      throw std::runtime_error("invalid virtual sensor height or input ground height");
    if (sensor_centered_) {
      // Sensor height comes from the actual mounting TF on the first cloud.
      processing_z_offset_=0;
    } else if (virtual_height>0) {
      processing_z_offset_=-virtual_height-input_ground_z_;
      private_.setParam("sensor_height",virtual_height);
      // A fused cloud has no single physical ray origin for reflected noise removal.
      private_.setParam("enable_RNR",false);
    } else if (input_ground_z_!=0) {
      throw std::runtime_error("input_ground_z requires a positive virtual_sensor_height");
    }
    if (!sensor_centered_) segmenter_.reset(new PatchWorkpp<pcl::PointXYZI>(&private_));
    ground_pub_=private_.advertise<sensor_msgs::PointCloud2>("ground",1);
    nonground_pub_=private_.advertise<sensor_msgs::PointCloud2>("nonground",1);
    frame_pub_=private_.advertise<patchworkpp::ClassifiedCloud>("classified",1);
    status_pub_=private_.advertise<std_msgs::String>("status",1);
    subscriber_=nh_.subscribe(topic,1,&SensorPreview::callback,this);
    ROS_INFO("Patchwork++ PREVIEW ONLY: %s, frame %s, rate cap %.1f Hz, internal Z shift %.3f m",
             topic.c_str(),expected_frame_.c_str(),max_rate_,processing_z_offset_);
    if (near_ground_override_enabled_)
      ROS_INFO("Near-ground override: base_link X [%.2f, %.2f], Y [%.2f, %.2f], road Z %.2f +/- %.2f m",
               near_ground_min_x_,near_ground_max_x_,near_ground_min_y_,near_ground_max_y_,
               input_ground_z_,near_ground_height_);
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"patchworkpp_sensor_preview");
  try { SensorPreview node; ros::spin(); }
  catch (const std::exception& exception) { ROS_FATAL("Patchwork++ startup: %s",exception.what()); return 1; }
  return 0;
}

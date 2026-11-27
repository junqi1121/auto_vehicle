// Fuse classified sensor clouds only after each sensor has run its own fitter.
// Output stamps remain acquisition stamps: missing/stale evidence cannot become
// a fresh empty cloud that downstream interprets as an obstacle-free scene.
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <patchworkpp/ClassifiedCloud.h>
#include <algorithm>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <array>
#include <map>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

class ClassifiedCloudMerger {
  using Cloud=sensor_msgs::PointCloud2;
  using Clock=std::chrono::steady_clock;
  using Frame=patchworkpp::ClassifiedCloud;
  struct Pending { Frame::ConstPtr message; Clock::time_point received; };
  struct Counters {
    uint64_t received=0, invalid=0, duplicate=0, expired=0, overflow=0,
             superseded=0, invalid_flush=0, fusion_failed=0;
  };
  std::array<Counters,2> counters_;
  uint64_t fused_=0, loose_pairs_=0;
  Clock::time_point started_{Clock::now()};
  ros::NodeHandle nh_, private_{"~"};
  std::array<ros::Subscriber,2> subscribers_;
  std::array<std::map<ros::Time,Pending>,2> pending_;
  std::array<ros::Time,2> used_;
  ros::Publisher ground_pub_, nonground_pub_, status_pub_, valid_pub_;
  ros::WallTimer watchdog_;
  Clock::time_point last_success_{};
  ros::Time last_stamp_;
  bool valid_=false, self_filter_=true, near_override_=true;
  double max_skew_, preferred_skew_, sync_wait_, timeout_, min_r_, max_r_, ground_z_;
  double self_min_x_, self_max_x_, self_min_y_, self_max_y_;
  double near_min_x_, near_max_x_, near_min_y_, near_max_y_, near_height_;
  int max_points_, queue_size_;

  bool fresh(ros::Time stamp) const {
    const double age=(ros::Time::now()-stamp).toSec();
    return !stamp.isZero() && age>=-0.1 && age<=timeout_;
  }
  void report(bool valid,const std::string& text) {
    valid_=valid;
    std_msgs::Bool flag; flag.data=valid; valid_pub_.publish(flag);
    std::ostringstream detail;
    detail<<(valid ? "DUAL SENSOR OK: " : "INVALID: ")<<text
          <<"; fused_frames="<<fused_<<"; fused_hz="
          <<fused_/std::max(0.001,std::chrono::duration<double>(Clock::now()-started_).count())
          <<"; loose_pairs="<<loose_pairs_;
    for (unsigned sensor=0;sensor<2;++sensor) {
      const auto& c=counters_[sensor];
      detail<<"; "<<(sensor==0 ? "helios" : "e1")<<"{queued="<<pending_[sensor].size()
            <<",received="<<c.received<<",invalid="<<c.invalid<<",duplicate_or_old="<<c.duplicate
            <<",expired="<<c.expired<<",overflow="<<c.overflow
            <<",unmatched_superseded="<<c.superseded<<",invalid_flush="<<c.invalid_flush
            <<",fusion_failed="<<c.fusion_failed<<"}";
    }
    std_msgs::String status; status.data=detail.str();
    status_pub_.publish(status);
    if (!valid) ROS_WARN_THROTTLE(2,"Classified merger: %s",text.c_str());
  }
  void validateLayout(const Cloud& cloud) const {
    const uint16_t endian=1;
    const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
    if ((cloud.header.frame_id!="base_link" && cloud.header.frame_id!="/base_link") ||
        !fresh(cloud.header.stamp) || cloud.point_step==0 || cloud.is_bigendian!=host_big ||
        static_cast<uint64_t>(cloud.width)*cloud.height>static_cast<uint64_t>(max_points_) ||
        static_cast<uint64_t>(cloud.width)*cloud.point_step>cloud.row_step ||
        static_cast<uint64_t>(cloud.row_step)*cloud.height>cloud.data.size())
      throw std::runtime_error("invalid/stale classified cloud layout/frame/stamp");
    for (const std::string field:{"x","y","z","intensity"}) {
      bool found=false;
      for (const auto& f:cloud.fields)
        if (f.name==field && f.count==1 && f.datatype==sensor_msgs::PointField::FLOAT32 &&
            static_cast<uint64_t>(f.offset)+4<=cloud.point_step) found=true;
      if (!found) throw std::runtime_error("classified cloud missing FLOAT32 "+field);
    }
  }
  void append(const Cloud& message,bool nonground,
              pcl::PointCloud<pcl::PointXYZI>& ground,pcl::PointCloud<pcl::PointXYZI>& obstacles) {
    pcl::PointCloud<pcl::PointXYZI> input;
    pcl::fromROSMsg(message,input);
    for (auto p:input) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      // Each fitter already applied its static sensor -> base_link mounting TF.
      // Join those coordinates directly; no inter-scan motion compensation or
      // dynamic map/odom transform is required by this combiner.
      const double range=std::hypot(p.x,p.y);
      if (range<=min_r_ || range>max_r_) continue;
      if (self_filter_ && p.x>=self_min_x_ && p.x<=self_max_x_ &&
          p.y>=self_min_y_ && p.y<=self_max_y_) continue;
      const bool force_ground=near_override_ && p.x>=near_min_x_ && p.x<=near_max_x_ &&
          p.y>=near_min_y_ && p.y<=near_max_y_ &&
          std::abs(p.z-ground_z_)<=near_height_;
      if (!std::isfinite(p.intensity)) p.intensity=0;
      (nonground && !force_ground ? obstacles : ground).push_back(p);
    }
  }
  void publishCloud(pcl::PointCloud<pcl::PointXYZI>& cloud,ros::Time stamp,ros::Publisher& pub) {
    cloud.width=cloud.size(); cloud.height=1; cloud.is_dense=true;
    Cloud message; pcl::toROSMsg(cloud,message);
    message.header.frame_id="base_link"; message.header.stamp=stamp;
    pub.publish(message);
  }
  void validateFrame(const Frame& frame) const {
    if (!frame.valid) throw std::runtime_error("fitter invalid: "+frame.error);
    if ((frame.header.frame_id!="base_link" && frame.header.frame_id!="/base_link") ||
        !fresh(frame.header.stamp)) throw std::runtime_error("invalid/stale atomic frame");
    uint64_t total=0;
    for (const auto* cloud:{&frame.ground,&frame.nonground}) {
      if (cloud->header.stamp!=frame.header.stamp || cloud->header.frame_id!=frame.header.frame_id)
        throw std::runtime_error("classification headers do not match acquisition header");
      validateLayout(*cloud);
      total+=static_cast<uint64_t>(cloud->width)*cloud->height;
    }
    if (total>static_cast<uint64_t>(max_points_))
      throw std::runtime_error("classified acquisition exceeds point budget");
  }
  void fuse(const Frame& helios,const Frame& e1) {
    const auto hs=helios.header.stamp, es=e1.header.stamp;
    // Oldest input stamp conservatively bounds freshness of the whole result.
    const auto stamp=std::min(hs,es);
    uint64_t total=0;
    for (const auto* c:{&helios.ground,&helios.nonground,&e1.ground,&e1.nonground})
      total+=static_cast<uint64_t>(c->width)*c->height;
    if (total>static_cast<uint64_t>(max_points_))
      throw std::runtime_error("combined classified cloud exceeds point budget");
    pcl::PointCloud<pcl::PointXYZI> ground, obstacles;
    ground.reserve(total); obstacles.reserve(total);
    append(helios.ground,false,ground,obstacles);
    append(helios.nonground,true,ground,obstacles);
    append(e1.ground,false,ground,obstacles);
    append(e1.nonground,true,ground,obstacles);
    if (!fresh(hs) || !fresh(es)) throw std::runtime_error("inputs expired during fusion");
    publishCloud(ground,stamp,ground_pub_); publishCloud(obstacles,stamp,nonground_pub_);
    last_stamp_=stamp; last_success_=Clock::now(); ++fused_;
    if (std::abs((hs-es).toSec())>preferred_skew_) ++loose_pairs_;
    std::ostringstream text;
    text<<"frame=base_link; ground="<<ground.size()<<"; nonground="<<obstacles.size()
        <<"; sensor_stamp_skew="<<std::abs((hs-es).toSec())
        <<"; stamp="<<stamp<<"; transport=atomic_classification; independent sensor fits; "
        <<"static mounting TF only; motion_compensation=disabled";
    // Report after consuming the pair, so queue diagnostics show retained work.
    valid_=true;
    latest_result_=text.str();
  }
  std::string latest_result_;
  void prune() {
    for (unsigned sensor=0;sensor<2;++sensor) {
      auto& queue=pending_[sensor];
      for (auto it=queue.begin();it!=queue.end();) {
        if (!fresh(it->first)) { it=queue.erase(it); ++counters_[sensor].expired; }
        else ++it;
      }
      while (queue.size()>static_cast<std::size_t>(queue_size_)) {
        queue.erase(queue.begin()); ++counters_[sensor].overflow;
      }
    }
  }
  void tryFuse() {
    prune();
    const auto now=Clock::now();
    auto best_h=pending_[0].end(), best_e=pending_[1].end();
    double best_skew=std::numeric_limits<double>::infinity();
    for (auto h=pending_[0].begin();h!=pending_[0].end();++h) {
      for (auto e=pending_[1].begin();e!=pending_[1].end();++e) {
        const double skew=std::abs((h->first-e->first).toSec());
        if (skew>max_skew_) continue;
        // Let an opposite scan finish its fitter before accepting a looser pair.
        // A close match is immediate; fallback still obeys the 100 ms hard limit.
        const double waited=std::chrono::duration<double>(
            now-std::max(h->second.received,e->second.received)).count();
        if (skew>preferred_skew_ && waited<sync_wait_) continue;
        if (skew<=best_skew) { best_h=h; best_e=e; best_skew=skew; }
      }
    }
    if (best_h==pending_[0].end()) return;
    const auto hs=best_h->first, es=best_e->first;
    try {
      fuse(*best_h->second.message,*best_e->second.message);
    } catch (const std::exception& e) {
      // Drop only the failed pair. Other complete acquisitions remain usable.
      pending_[0].erase(best_h); pending_[1].erase(best_e);
      ++counters_[0].fusion_failed; ++counters_[1].fusion_failed;
      report(false,e.what()); return;
    }
    used_[0]=hs; used_[1]=es;
    for (unsigned sensor=0;sensor<2;++sensor) {
      auto& queue=pending_[sensor];
      const auto end=queue.upper_bound(used_[sensor]);
      const auto consumed=std::distance(queue.begin(),end);
      counters_[sensor].superseded+=consumed-1;
      queue.erase(queue.begin(),end);
    }
    report(true,latest_result_);
  }
  void receive(unsigned sensor,const Frame::ConstPtr& message) {
    ++counters_[sensor].received;
    try { validateFrame(*message); }
    catch (const std::exception& e) {
      ++counters_[sensor].invalid;
      counters_[sensor].invalid_flush+=pending_[sensor].size();
      pending_[sensor].clear(); // Never discard the other sensor's healthy queue.
      report(false,std::string(sensor==0 ? "helios: " : "e1: ")+e.what()); return;
    }
    if (message->header.stamp<=used_[sensor] || pending_[sensor].count(message->header.stamp)) {
      ++counters_[sensor].duplicate; return;
    }
    pending_[sensor].emplace(message->header.stamp,Pending{message,Clock::now()});
    tryFuse();
  }
public:
  ClassifiedCloudMerger() {
    private_.param("max_stamp_skew",max_skew_,0.1);
    private_.param("cloud_timeout",timeout_,1.0);
    private_.param("preferred_stamp_skew",preferred_skew_,0.02);
    private_.param("sync_wait",sync_wait_,0.03);
    private_.param("sync_queue_size",queue_size_,8);
    private_.param("min_r",min_r_,0.5); private_.param("max_r",max_r_,30.0);
    private_.param("max_input_points",max_points_,2000000);
    private_.param("self_filter_enabled",self_filter_,true);
    private_.param("self_min_x",self_min_x_,-1.2); private_.param("self_max_x",self_max_x_,2.8);
    private_.param("self_min_y",self_min_y_,-0.9); private_.param("self_max_y",self_max_y_,0.9);
    private_.param("near_ground_override_enabled",near_override_,true);
    private_.param("near_ground_min_x",near_min_x_,2.8); private_.param("near_ground_max_x",near_max_x_,5.0);
    private_.param("near_ground_min_y",near_min_y_,-2.35); private_.param("near_ground_max_y",near_max_y_,2.35);
    private_.param("near_ground_height",near_height_,0.25); private_.param("input_ground_z",ground_z_,0.0);
    for (double value:{max_skew_,preferred_skew_,sync_wait_,timeout_,min_r_,max_r_,ground_z_,self_min_x_,self_max_x_,
                       self_min_y_,self_max_y_,near_min_x_,near_max_x_,near_min_y_,near_max_y_,near_height_})
      if (!std::isfinite(value)) throw std::runtime_error("nonfinite fusion configuration");
    if (max_skew_<0 || max_skew_>0.2 || preferred_skew_<0 || preferred_skew_>max_skew_ ||
        sync_wait_<0 || sync_wait_>0.1 || queue_size_<1 || queue_size_>32 || timeout_<=0 || timeout_>2 ||
        min_r_<0 || max_r_<=min_r_ || max_points_<1 || max_points_>2000000 ||
        self_min_x_>=self_max_x_ || self_min_y_>=self_max_y_ ||
        near_min_x_>=near_max_x_ || near_min_y_>=near_max_y_ || near_height_<=0)
      throw std::runtime_error("invalid fusion configuration");
    ground_pub_=private_.advertise<Cloud>("ground",1);
    nonground_pub_=private_.advertise<Cloud>("nonground",1);
    status_pub_=private_.advertise<std_msgs::String>("status",1,true);
    valid_pub_=private_.advertise<std_msgs::Bool>("valid",1,true);
    for (unsigned sensor=0;sensor<2;++sensor) {
      const std::string name=sensor==0 ? "helios" : "e1";
      std::string base;
      private_.param<std::string>(name+"_namespace",base,"/patchworkpp/"+name);
      subscribers_[sensor]=nh_.subscribe<Frame>(base+"/classified",4,
          [this,sensor](const Frame::ConstPtr& m) { receive(sensor,m); },
          ros::VoidConstPtr(),ros::TransportHints().tcpNoDelay());
    }
    watchdog_=nh_.createWallTimer(ros::WallDuration(0.01),[this](const ros::WallTimerEvent&) {
      tryFuse();
      if (valid_ && (!fresh(last_stamp_) ||
          std::chrono::duration<double>(Clock::now()-last_success_).count()>timeout_))
        report(false,"waiting for fresh synchronized classifications from BOTH sensors");
    });
    report(false,"waiting for both classified sensors");
  }
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"classified_cloud_merger");
  try { ClassifiedCloudMerger node; ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL("Classified fusion startup: %s",e.what()); return 1; }
}

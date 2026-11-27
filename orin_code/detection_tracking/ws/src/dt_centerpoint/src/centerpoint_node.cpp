#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <jsk_recognition_msgs/BoundingBoxArray.h>
#include <dt_msgs/Detection3DArray.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

#include "centerpoint.h"
#include "common.h"

namespace {
constexpr double kPi = 3.14159265358979323846;
const char* const kClasses[] = {"car", "truck", "construction_vehicle", "bus", "trailer",
                              "barrier", "motorcycle", "bicycle", "pedestrian", "traffic_cone"};
struct Point { double x, y, z; float intensity; };
struct Sweep { ros::Time stamp; std::vector<Point> points_fixed; };
using SteadyClock = std::chrono::steady_clock;
double millisecondsSince(const SteadyClock::time_point& start) {
  return std::chrono::duration<double, std::milli>(SteadyClock::now() - start).count();
}
struct Snapshot {
  ros::Time stamp;
  tf2::Transform model_from_fixed;
  uint64_t generation, time_epoch;
  std::vector<std::shared_ptr<const Sweep>> sweeps;
  SteadyClock::time_point received, queued;
};
// Constructed, used, and destroyed exclusively by the inference worker.
struct GpuRuntime {
  std::unique_ptr<CenterPoint> detector;
  cudaStream_t stream = nullptr;
  float* points = nullptr;
  ~GpuRuntime() {
    if (stream) cudaStreamSynchronize(stream);
    detector.reset();
    if (points) cudaFree(points);
    if (stream) cudaStreamDestroy(stream);
  }
};

void cudaCheck(cudaError_t result, const char* action) {
  if (result != cudaSuccess) throw std::runtime_error(std::string(action) + ": " + cudaGetErrorString(result));
}
bool readable(const std::string& filename) {
  std::ifstream input(filename.c_str(), std::ios::binary);
  return input.good() && input.peek() != std::ifstream::traits_type::eof();
}
size_t fieldSize(uint8_t type) {
  using F = sensor_msgs::PointField;
  switch (type) {
    case F::INT8: case F::UINT8: return 1;
    case F::INT16: case F::UINT16: return 2;
    case F::INT32: case F::UINT32: case F::FLOAT32: return 4;
    case F::FLOAT64: return 8;
    default: throw std::runtime_error("Unsupported PointCloud2 field datatype");
  }
}
template<class T> T readScalar(const uint8_t* source, bool swap) {
  uint8_t bytes[sizeof(T)];
  for (size_t i = 0; i < sizeof(T); ++i) bytes[i] = source[swap ? sizeof(T) - 1 - i : i];
  T value;
  std::memcpy(&value, bytes, sizeof(T));
  return value;
}
double number(const uint8_t* source, uint8_t type, bool swap) {
  using F = sensor_msgs::PointField;
  switch (type) {
    case F::INT8: return readScalar<int8_t>(source, swap);
    case F::UINT8: return readScalar<uint8_t>(source, swap);
    case F::INT16: return readScalar<int16_t>(source, swap);
    case F::UINT16: return readScalar<uint16_t>(source, swap);
    case F::INT32: return readScalar<int32_t>(source, swap);
    case F::UINT32: return readScalar<uint32_t>(source, swap);
    case F::FLOAT32: return readScalar<float>(source, swap);
    case F::FLOAT64: return readScalar<double>(source, swap);
    default: throw std::runtime_error("Unsupported PointCloud2 datatype");
  }
}
const sensor_msgs::PointField& field(const sensor_msgs::PointCloud2& cloud, const std::string& name) {
  const sensor_msgs::PointField* result = nullptr;
  for (const auto& candidate : cloud.fields) {
    if (candidate.name != name) continue;
    if (result) throw std::runtime_error("Duplicate PointCloud2 field: " + name);
    result = &candidate;
  }
  if (!result || result->count != 1) throw std::runtime_error("Missing or nonscalar PointCloud2 field: " + name);
  if (static_cast<uint64_t>(result->offset) + fieldSize(result->datatype) > cloud.point_step)
    throw std::runtime_error("PointCloud2 field exceeds point_step: " + name);
  return *result;
}
tf2::Transform transform(const geometry_msgs::TransformStamped& message) {
  tf2::Transform result;
  tf2::fromMsg(message.transform, result);
  const auto& q = result.getRotation();
  const auto& p = result.getOrigin();
  if (!std::isfinite(q.length2()) || std::abs(q.length2() - 1.0) > 0.01 ||
      !std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()))
    throw std::runtime_error("Nonfinite or invalid TF transform");
  return result;
}
bool inModelRange(const tf2::Vector3& p) {
  return p.x() >= -54.0 && p.x() < 54.0 && p.y() >= -54.0 && p.y() < 54.0 && p.z() >= -5.0 && p.z() < 3.0;
}
}

class DetectorNode {
 public:
  DetectorNode() : nh_(), private_("~"), buffer_(ros::Duration(10.0)), listener_(buffer_) {
    std::string input, engine, backbone;
    private_.param<std::string>("input_topic", input, "/merged_points");
    private_.param<std::string>("model_frame", model_frame_, "helios");
    private_.param<std::string>("fixed_frame", fixed_frame_, "odom");
    private_.param<std::string>("visualization_frame", visualization_frame_, "map");
    private_.param<std::string>("engine_path", engine, "/home/paper/detection_tracking/models/centerpoint_rpn.plan");
    private_.param<std::string>("backbone_path", backbone,
        "/home/paper/detection_tracking/vendor/Lidar_AI_Solution/CUDA-CenterPoint/model/centerpoint.scn.onnx");
    private_.param("sweeps", sweep_count_, 10);
    private_.param("max_points", max_points_, 300000);
    private_.param("max_sweep_age_sec", max_sweep_age_, 1.2);
    private_.param("max_sweep_gap_sec", max_sweep_gap_, 0.3);
    private_.param("allow_delayed_inputs", allow_delayed_inputs_, true);
    private_.param("max_cloud_age_sec", max_cloud_age_, 0.5);
    private_.param("max_future_sec", max_future_, 0.1);
    private_.param("tf_timeout_sec", tf_timeout_, 0.02);
    private_.param("max_tf_linear_speed_mps", max_tf_speed_, 30.0);
    private_.param("max_tf_translation_slack_m", max_tf_translation_slack_, 0.5);
    private_.param("max_tf_angular_speed_radps", max_tf_angular_speed_, 2.0);
    private_.param("max_tf_rotation_slack_rad", max_tf_rotation_slack_, 0.15);
    private_.param("max_inference_hz", max_hz_, 0.0);
    private_.param("score_threshold", score_threshold_, 0.1);
    std::vector<std::string> output_classes = {"car", "truck", "bus", "motorcycle", "bicycle", "pedestrian"};
    XmlRpc::XmlRpcValue configured_classes;
    if (private_.getParam("output_classes", configured_classes)) {
      if (configured_classes.getType() != XmlRpc::XmlRpcValue::TypeArray || configured_classes.size() == 0)
        throw std::runtime_error("output_classes must be a nonempty list of native class names");
      output_classes.clear();
      for (int i = 0; i < configured_classes.size(); ++i) {
        if (configured_classes[i].getType() != XmlRpc::XmlRpcValue::TypeString)
          throw std::runtime_error("Every output_classes entry must be a class-name string");
        output_classes.push_back(static_cast<std::string>(configured_classes[i]));
      }
    }
    for (const std::string& name : output_classes) {
      int class_id = -1;
      for (int i = 0; i < 10; ++i) if (name == kClasses[i]) { class_id = i; break; }
      if (class_id < 0) throw std::runtime_error("Unknown native class in output_classes: " + name);
      if (output_class_enabled_[class_id])
        throw std::runtime_error("Duplicate class in output_classes: " + name);
      output_class_enabled_[class_id] = true;
      if (!output_classes_description_.empty()) output_classes_description_ += ",";
      output_classes_description_ += name;
    }
    int gpu = 0;
    bool verbose = false;
    private_.param("gpu_device", gpu, 0);
    private_.param("verbose", verbose, false);
    if (sweep_count_ != 10) throw std::runtime_error("Bundled checkpoint requires sweeps=10; select a matching model before changing this contract");
    if (max_points_ < sweep_count_ || max_points_ > static_cast<int>(MAX_POINTS_NUM) ||
        !std::isfinite(max_hz_) || max_hz_ < 0 || !std::isfinite(max_sweep_age_) || max_sweep_age_ <= 0 ||
        !std::isfinite(max_sweep_gap_) || max_sweep_gap_ <= 0 || !std::isfinite(max_cloud_age_) || max_cloud_age_ <= 0 ||
        !std::isfinite(tf_timeout_) || tf_timeout_ < 0 || !std::isfinite(max_future_) || max_future_ < 0 ||
        !std::isfinite(max_tf_speed_) || max_tf_speed_ <= 0 ||
        !std::isfinite(max_tf_translation_slack_) || max_tf_translation_slack_ < 0 ||
        !std::isfinite(max_tf_angular_speed_) || max_tf_angular_speed_ <= 0 ||
        !std::isfinite(max_tf_rotation_slack_) || max_tf_rotation_slack_ < 0 ||
        !std::isfinite(score_threshold_) || score_threshold_ < 0.1 || score_threshold_ > 1.0 ||
        model_frame_.empty() || fixed_frame_.empty() || visualization_frame_.empty() || model_frame_ == fixed_frame_)
      throw std::runtime_error("Invalid detector bounds, timing, score, or frame parameters; max_inference_hz must be finite and >= 0 (0 is uncapped)");
    // Avoid duration overflow for a positive cap that cannot be represented by the steady clock.
    if (max_hz_ > 0) {
      const double period = 1.0 / max_hz_;
      const double available = std::chrono::duration<double>(SteadyClock::time_point::max() - SteadyClock::now()).count();
      if (!std::isfinite(period) || period >= available)
        throw std::runtime_error("max_inference_hz period exceeds the steady clock range");
      inference_period_ = std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(period));
      if (inference_period_ <= SteadyClock::duration::zero()) inference_period_ = SteadyClock::duration(1);
    }
    detections_ = advertise<dt_msgs::Detection3DArray>("detections");
    boxes_ = advertise<jsk_recognition_msgs::BoundingBoxArray>("detections/boxes");
    diagnostics_ = advertise<diagnostic_msgs::DiagnosticArray>("diagnostics/centerpoint");
    // Check paths before starting the only thread allowed to touch CUDA.
    if (!readable(engine)) throw std::runtime_error("TensorRT engine missing/unreadable: " + engine +
        ". Build it manually in a maintenance window with the installed TensorRT version; this node never builds engines.");
    if (!readable(backbone)) throw std::runtime_error("SCN ONNX missing/unreadable: " + backbone);
    worker_ = std::thread(&DetectorNode::worker, this, engine, backbone, gpu, verbose);
    try {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock, [this] { return worker_ready_; });
      if (!worker_error_.empty()) throw std::runtime_error(worker_error_);
      subscriber_ = nh_.subscribe(input, 1, &DetectorNode::cloud, this);
      heartbeat_ = nh_.createWallTimer(ros::WallDuration(1.0), &DetectorNode::heartbeat, this);
      statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, "Waiting for ten timestamp-valid, transform-aligned sweeps");
    } catch (...) {
      stopWorker();
      throw;
    }
    ROS_INFO("CUDA-CenterPoint input=%s, model_frame=%s, fixed_frame=%s, max_inference_hz=%.2f (0=uncapped), sweeps=%d",
             input.c_str(), model_frame_.c_str(), fixed_frame_.c_str(), max_hz_, sweep_count_);
  }
  ~DetectorNode() {
    subscriber_.shutdown();
    heartbeat_.stop();
    stopWorker();
  }
 private:
  template<class T> ros::Publisher advertise(const std::string& topic) {
    const std::string resolved = nh_.resolveName(topic);
    if (resolved.compare(0, 4, "/dt/") != 0)
      throw std::runtime_error("All detector output topics must resolve under /dt/: " + resolved);
    return nh_.advertise<T>(resolved, 1, false);
  }
  void stopWorker() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
      ++generation_;
      pending_.reset();
    }
    condition_.notify_all();
    if (worker_.joinable()) worker_.join();
  }
  // Every mutable diagnostic/cache field is protected by mutex_. Callers hold it.
  void statusLocked(uint8_t level, const std::string& text) {
    last_status_ = text;
    last_level_ = level;
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = ros::Time::now();
    diagnostic_msgs::DiagnosticStatus item;
    item.name = "dt/centerpoint";
    item.hardware_id = "jetson_agx_orin";
    item.level = level;
    item.message = text;
    auto add = [&item](const std::string& key, const std::string& value) {
      diagnostic_msgs::KeyValue pair; pair.key = key; pair.value = value; item.values.push_back(pair);
    };
    add("cached_sweeps", std::to_string(cache_.size()));
    add("received_clouds", std::to_string(received_));
    add("accepted_sweeps", std::to_string(accepted_sweeps_));
    add("complete_snapshots", std::to_string(complete_snapshots_));
    add("dispatched_snapshots", std::to_string(dispatched_snapshots_));
    add("inference_calls", std::to_string(inference_calls_));
    add("dropped_clouds", std::to_string(dropped_));
    add("pending_snapshot", pending_ ? "true" : "false");
    add("pending_replacements", std::to_string(pending_replacements_));
    add("rate_limit_skips", std::to_string(rate_limit_skips_));
    add("invalidated_snapshots", std::to_string(invalidated_snapshots_));
    add("invalidated_results", std::to_string(invalidated_results_));
    add("non_increasing_dispatch_skips", std::to_string(non_increasing_dispatch_skips_));
    add("history_generation", std::to_string(generation_));
    add("time_epoch", std::to_string(time_epoch_));
    add("history_resets", std::to_string(history_resets_));
    add("last_history_reset_reason", last_history_reset_reason_);
    add("observed_input_gaps", std::to_string(observed_input_gaps_));
    add("aged_sweeps_evicted", std::to_string(aged_sweeps_evicted_));
    add("last_input_gap_sec", std::to_string(last_input_gap_));
    add("worker_busy", worker_busy_ ? "true" : "false");
    add("waiting_for_rate_limit", rate_waiting_ ? "true" : "false");
    add("max_inference_hz", std::to_string(max_hz_));
    add("cadence_policy", max_hz_ == 0 ? "uncapped; newest complete snapshot; no backlog" : "steady-clock cap; newest complete snapshot; no catch-up backlog");
    add("last_callback_ms", std::to_string(last_callback_ms_));
    add("max_callback_ms", std::to_string(max_callback_ms_));
    add("last_pending_wait_ms", std::to_string(last_pending_wait_ms_));
    add("last_receipt_to_dispatch_ms", std::to_string(last_receipt_to_dispatch_ms_));
    add("last_packing_ms", std::to_string(last_packing_ms_));
    add("last_inference_points", std::to_string(last_points_));
    add("successful_frames", std::to_string(successful_));
    add("last_inference_ms", std::to_string(last_inference_ms_));
    add("inference_timing_scope", "host wall time: input copy, doinfer CPU/CUDA work and waits, stream completion");
    add("stage_timings_complete", last_stage_timings_.complete ? "true" : "false");
    add("last_voxelization_ms", std::to_string(last_stage_timings_.voxelization_ms));
    add("last_backbone_ms", std::to_string(last_stage_timings_.backbone_ms));
    add("last_head_ms", std::to_string(last_stage_timings_.head_ms));
    add("last_postprocess_ms", std::to_string(last_stage_timings_.postprocess_ms));
    add("last_valid_voxels", std::to_string(last_stage_timings_.valid_voxels));
    add("stage_timing_scope", "CUDA-event elapsed intervals can include scheduling contention and CPU submission gaps; not isolated GPU compute");
    add("last_output_preparation_ms", std::to_string(last_output_preparation_ms_));
    add("last_publication_ms", std::to_string(last_publication_ms_));
    add("last_processing_ms", std::to_string(last_processing_ms_));
    add("last_receipt_to_publication_ms", std::to_string(last_receipt_to_publication_ms_));
    add("allow_delayed_inputs", allow_delayed_inputs_ ? "true" : "false");
    add("age_threshold_sec", std::to_string(max_cloud_age_));
    add("last_input_stamp_sec", std::to_string(last_received_stamp_.toSec()));
    add("last_input_age_sec", std::to_string(last_input_age_));
    add("last_result_stamp_sec", std::to_string(last_result_stamp_.toSec()));
    add("last_result_age_sec", std::to_string(last_result_age_));
    add("last_result_delayed", last_result_delayed_ ? "true" : "false");
    add("last_published_stamp_sec", std::to_string(last_published_stamp_.toSec()));
    add("last_published_age_sec", std::to_string(last_published_age_));
    const double current_published_age = last_published_stamp_.isZero() || array.header.stamp.isZero()
        ? std::numeric_limits<double>::quiet_NaN() : (array.header.stamp - last_published_stamp_).toSec();
    add("current_published_age_sec", std::to_string(current_published_age));
    add("measurement_fresh", last_published_epoch_ == time_epoch_ && std::isfinite(current_published_age) &&
        current_published_age >= -max_future_ && current_published_age <= max_cloud_age_ ? "true" : "false");
    add("delayed_results_published", std::to_string(delayed_results_published_));
    add("last_sweep_span_sec", std::to_string(last_sweep_span_));
    add("input_frame", last_source_frame_);
    add("output_classes", output_classes_description_);
    add("class_filter_scope", "publication only; all ten native model classes still run through inference");
    add("intensity_out_of_range", std::to_string(intensity_rejected_));
    add("model_frame", model_frame_);
    add("fixed_frame", fixed_frame_);
    add("visualization_frame", visualization_frame_);
    add("visualization_status", visualization_status_);
    add("visualization_error", visualization_error_);
    add("motion_alignment", "rigid sweep alignment; no within-scan deskew");
    add("counter_scope", "received counts delivered callbacks; pending replacements coalesce complete snapshots; transport queue overwrites are not directly observable");
    array.status.push_back(item);
    diagnostics_.publish(array);
  }
  void heartbeat(const ros::WallTimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!worker_error_.empty()) statusLocked(diagnostic_msgs::DiagnosticStatus::ERROR, worker_error_);
    else if (!received_ || std::chrono::duration<double>(SteadyClock::now() - last_received_clock_).count() > max_cloud_age_)
      statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, "No recent input cloud received");
    else statusLocked(last_level_, last_status_);
  }
  void resetHistoryLocked(const std::string& reason) {
    cache_.clear();
    if (pending_) ++invalidated_snapshots_;
    pending_.reset();
    ++generation_;
    ++history_resets_;
    last_history_reset_reason_ = reason;
    condition_.notify_one();
  }
  void rejectLocked(const std::string& reason, bool clear = true) {
    ++dropped_;
    if (clear) resetHistoryLocked(reason);
    statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, reason);
    ROS_WARN_THROTTLE(2.0, "CenterPoint dropped cloud: %s", reason.c_str());
  }
  std::string timestampProblem(const ros::Time& stamp, double& age) const {
    age = std::numeric_limits<double>::quiet_NaN();
    if (stamp.isZero()) return "Cloud acquisition timestamp is zero";
    const ros::Time now = ros::Time::now();
    if (now.isZero()) return "ROS clock is unavailable or zero";
    age = (now - stamp).toSec();
    if (!std::isfinite(age)) return "Cloud timestamp age is invalid";
    if (age < -max_future_) return "Cloud timestamp exceeds the future tolerance";
    if (!allow_delayed_inputs_ && age > max_cloud_age_)
      return "Cloud age exceeds the configured threshold (allow_delayed_inputs=false)";
    return std::string();
  }
  std::vector<Point> parse(const sensor_msgs::PointCloud2& cloud, const tf2::Transform& fixed_from_source,
                           uint64_t& intensity_rejected) const {
    if (!cloud.width || !cloud.height || !cloud.point_step ||
        static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
        static_cast<uint64_t>(cloud.row_step) * cloud.height > cloud.data.size())
      throw std::runtime_error("Malformed or empty PointCloud2 dimensions/data");
    const auto& fx = field(cloud, "x"); const auto& fy = field(cloud, "y");
    const auto& fz = field(cloud, "z"); const auto& fi = field(cloud, "intensity");
    const uint16_t endian_check = 1;
    const bool host_big = *reinterpret_cast<const uint8_t*>(&endian_check) == 0;
    const bool swap = cloud.is_bigendian != host_big;
    // Bound CPU work and memory even for malformed/high-density publishers.
    const uint64_t total = static_cast<uint64_t>(cloud.width) * cloud.height;
    const uint64_t stride = std::max<uint64_t>(1, (total + MAX_POINTS_NUM - 1) / MAX_POINTS_NUM);
    std::vector<Point> points;
    points.reserve(static_cast<size_t>(std::min<uint64_t>(total, MAX_POINTS_NUM)));
    for (uint64_t i = 0; i < total; i += stride) {
      const size_t offset = static_cast<size_t>(i / cloud.width) * cloud.row_step +
                            static_cast<size_t>(i % cloud.width) * cloud.point_step;
      const uint8_t* p = cloud.data.data() + offset;
      const double x = number(p + fx.offset, fx.datatype, swap);
      const double y = number(p + fy.offset, fy.datatype, swap);
      const double z = number(p + fz.offset, fz.datatype, swap);
      const double intensity = number(p + fi.offset, fi.datatype, swap);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(intensity)) continue;
      if (intensity < 0 || intensity > 255) { ++intensity_rejected; continue; }
      const tf2::Vector3 q = fixed_from_source * tf2::Vector3(x, y, z);
      if (!std::isfinite(q.x()) || !std::isfinite(q.y()) || !std::isfinite(q.z())) continue;
      points.push_back({q.x(), q.y(), q.z(), static_cast<float>(intensity)});
    }
    const size_t limit = static_cast<size_t>(max_points_ / sweep_count_);
    if (points.size() > limit) {
      std::vector<Point> selected;
      selected.reserve(limit);
      for (size_t i = 0; i < limit; ++i) selected.push_back(points[i * points.size() / limit]);
      points.swap(selected);
    }
    return points;
  }
  void cloud(const sensor_msgs::PointCloud2ConstPtr& message) {
    const auto start = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++received_;
      last_received_clock_ = start;
      last_received_stamp_ = message->header.stamp;
      if (stopping_) return;
    }
    try {
      acquire(*message, start);
    } catch (const tf2::TransformException& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      rejectLocked(std::string("Acquisition-time TF unavailable: ") + error.what());
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      rejectLocked(error.what());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    last_callback_ms_ = millisecondsSince(start);
    max_callback_ms_ = std::max(max_callback_ms_, last_callback_ms_);
  }
  void acquire(const sensor_msgs::PointCloud2& message, const SteadyClock::time_point& received) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::string problem = timestampProblem(message.header.stamp, last_input_age_);
      if (!problem.empty()) { rejectLocked(problem); return; }
      if (message.header.frame_id.empty()) { rejectLocked("Input frame_id is empty"); return; }
      if (!last_input_stamp_.isZero() && message.header.stamp <= last_input_stamp_) {
        if (message.header.stamp < last_input_stamp_) ++time_epoch_;
        last_input_stamp_ = message.header.stamp;
        rejectLocked("Non-increasing input timestamp; sweep history reset"); return;
      }
      last_input_gap_ = last_input_stamp_.isZero() ? 0 : (message.header.stamp - last_input_stamp_).toSec();
      if (last_input_gap_ > max_sweep_gap_) {
        ++observed_input_gaps_;
        resetHistoryLocked("Input timestamp gap exceeds max_sweep_gap_sec");
      }
      last_input_stamp_ = message.header.stamp;
    }
    // TF lookup and parsing never hold the worker/cache mutex.
    const auto fixed_from_source = transform(buffer_.lookupTransform(fixed_frame_, message.header.frame_id,
        message.header.stamp, ros::Duration(tf_timeout_)));
    const auto model_from_fixed = transform(buffer_.lookupTransform(model_frame_, fixed_frame_,
        message.header.stamp, ros::Duration(tf_timeout_)));
    const tf2::Transform fixed_from_model = model_from_fixed.inverse();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double pose_dt = last_pose_stamp_.isZero() ? 0.0 : (message.header.stamp - last_pose_stamp_).toSec();
      bool jumped = false;
      if (pose_dt > 0 && pose_dt <= max_sweep_age_) {
        const double distance = (fixed_from_model.getOrigin() - last_model_pose_.getOrigin()).length();
        const double rotation = fixed_from_model.getRotation().angleShortestPath(last_model_pose_.getRotation());
        jumped = distance > max_tf_translation_slack_ + max_tf_speed_ * pose_dt ||
                 rotation > max_tf_rotation_slack_ + max_tf_angular_speed_ * pose_dt;
      }
      last_model_pose_ = fixed_from_model;
      last_pose_stamp_ = message.header.stamp;
      if (!last_source_frame_.empty() && last_source_frame_ != message.header.frame_id)
        resetHistoryLocked("Input frame changed");
      last_source_frame_ = message.header.frame_id;
      if (jumped) { rejectLocked("TF motion discontinuity; temporal history reset"); return; }
    }
    std::shared_ptr<Sweep> sweep(new Sweep);
    sweep->stamp = message.header.stamp;
    uint64_t intensity_rejected = 0;
    sweep->points_fixed = parse(message, fixed_from_source, intensity_rejected);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_) return;
      intensity_rejected_ += intensity_rejected;
      if (sweep->points_fixed.empty()) { rejectLocked("No finite points with valid raw intensity"); return; }
      // The worker holds immutable shared sweeps: rolling eviction cannot mutate its snapshot.
      cache_.push_back(sweep);
      ++accepted_sweeps_;
      while (!cache_.empty() && (message.header.stamp - cache_.front()->stamp).toSec() > max_sweep_age_) {
        cache_.pop_front();
        ++aged_sweeps_evicted_;
      }
      while (cache_.size() > static_cast<size_t>(sweep_count_)) cache_.pop_front();
      if (cache_.size() < static_cast<size_t>(sweep_count_)) {
        statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, "Accumulating ten transform-aligned sweeps"); return;
      }
      last_sweep_span_ = (cache_.back()->stamp - cache_.front()->stamp).toSec();
      std::shared_ptr<Snapshot> snapshot(new Snapshot);
      snapshot->stamp = message.header.stamp;
      snapshot->model_from_fixed = model_from_fixed;
      snapshot->generation = generation_;
      snapshot->time_epoch = time_epoch_;
      snapshot->received = received;
      snapshot->queued = SteadyClock::now();
      snapshot->sweeps.assign(cache_.begin(), cache_.end());
      ++complete_snapshots_;
      if (pending_) {
        ++pending_replacements_;
        if (rate_waiting_) ++rate_limit_skips_;
      }
      pending_ = snapshot;
    }
    condition_.notify_one();
  }
  void worker(std::string engine, std::string backbone, int gpu, bool verbose) {
    // No main-thread CUDA calls: initialization, scratch buffers, engine and cleanup all live here.
    try {
      GpuRuntime runtime;
      cudaCheck(cudaSetDevice(gpu), "cudaSetDevice");
      cudaDeviceProp properties;
      cudaCheck(cudaGetDeviceProperties(&properties, gpu), "cudaGetDeviceProperties");
      if (properties.major != 8 || properties.minor != 7)
        throw std::runtime_error("This build requires Orin compute capability 8.7");
      cudaCheck(cudaStreamCreate(&runtime.stream), "cudaStreamCreate");
      runtime.detector.reset(new CenterPoint(engine, verbose, backbone));
      if (runtime.detector->prepare() != 0) throw std::runtime_error("CenterPoint resource preparation failed");
      cudaCheck(cudaMalloc(reinterpret_cast<void**>(&runtime.points), static_cast<size_t>(max_points_) * 5 * sizeof(float)), "cudaMalloc input");
      {
        std::lock_guard<std::mutex> lock(mutex_);
        worker_ready_ = true;
      }
      condition_.notify_all();
      while (true) {
        std::shared_ptr<const Snapshot> snapshot;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait(lock, [this] { return stopping_ || pending_; });
          if (stopping_) break;
          if (max_hz_ > 0 && next_start_set_ && SteadyClock::now() < next_start_) {
            rate_waiting_ = true;
            condition_.wait_until(lock, next_start_, [this] { return stopping_ || !pending_; });
            rate_waiting_ = false;
            if (stopping_) break;
            if (!pending_) continue;
          }
          snapshot = pending_;
          pending_.reset();
          if (snapshot->generation != generation_) { ++invalidated_snapshots_; continue; }
          // Ordinary history resets cannot redispatch a stamp. A clock rewind starts a new epoch.
          if (snapshot->time_epoch == last_dispatched_epoch_ && !last_dispatched_stamp_.isZero() &&
              snapshot->stamp <= last_dispatched_stamp_) {
            ++non_increasing_dispatch_skips_;
            statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, "Snapshot stamp does not exceed the last dispatched stamp");
            continue;
          }
          last_dispatched_stamp_ = snapshot->stamp;
          last_dispatched_epoch_ = snapshot->time_epoch;
          ++dispatched_snapshots_;
          worker_busy_ = true;
          last_pending_wait_ms_ = millisecondsSince(snapshot->queued);
          last_receipt_to_dispatch_ms_ = millisecondsSince(snapshot->received);
          if (max_hz_ > 0) {
            // No catch-up burst: an overrun starts a new period from this actual dispatch.
            next_start_ = SteadyClock::now() + inference_period_;
            next_start_set_ = true;
          }
        }
        process(*snapshot, runtime);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          worker_busy_ = false;
        }
      }
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      worker_error_ = std::string("CenterPoint inference worker stopped: ") + error.what();
      worker_ready_ = true;
      worker_busy_ = false;
      stopping_ = true;
      resetHistoryLocked(worker_error_);
      statusLocked(diagnostic_msgs::DiagnosticStatus::ERROR, worker_error_);
      ROS_FATAL("%s", worker_error_.c_str());
      condition_.notify_all();
    }
  }
  bool currentLocked(const Snapshot& snapshot, bool completed) {
    if (stopping_ || snapshot.generation != generation_) {
      if (completed) ++invalidated_results_;
      else ++invalidated_snapshots_;
      return false;
    }
    return true;
  }
  void process(const Snapshot& snapshot, GpuRuntime& runtime) {
    const auto start = SteadyClock::now();
    SteadyClock::time_point inference_start;
    bool inference_started = false, completed = false;
    // Keep host storage alive until outstanding work is drained on an exceptional GPU path.
    std::vector<float> input;
    try {
      input.reserve(static_cast<size_t>(max_points_) * 5);
      // Current sweep first. Feature 5 is relative age, never ring or absolute point time.
      for (auto it = snapshot.sweeps.rbegin(); it != snapshot.sweeps.rend(); ++it) {
        const float age = static_cast<float>((snapshot.stamp - (*it)->stamp).toSec());
        const size_t previous_size = input.size();
        for (const Point& p : (*it)->points_fixed) {
          const tf2::Vector3 q = snapshot.model_from_fixed * tf2::Vector3(p.x, p.y, p.z);
          if (!inModelRange(q)) continue;
          input.insert(input.end(), {static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()), p.intensity, age});
        }
        if (input.size() == previous_size)
          throw std::runtime_error("A cached sweep has no model-range points; refusing an incomplete temporal input");
      }
      const size_t points = input.size() / 5;
      if (!points || points > static_cast<size_t>(max_points_))
        throw std::runtime_error("Empty or oversized model input after range filtering");
      const double packing_ms = millisecondsSince(start);
      double age = 0;
      std::string problem = timestampProblem(snapshot.stamp, age);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        last_packing_ms_ = packing_ms;
        last_points_ = points;
        if (!currentLocked(snapshot, false)) return;
        if (!problem.empty()) { rejectLocked("Before inference: " + problem); return; }
        ++inference_calls_;
        last_stage_timings_ = CenterPoint::InferenceTimings();
      }
      inference_start = SteadyClock::now();
      inference_started = true;
      cudaCheck(cudaMemcpyAsync(runtime.points, input.data(), input.size() * sizeof(float), cudaMemcpyHostToDevice, runtime.stream), "copy input");
      if (runtime.detector->doinfer(runtime.points, static_cast<unsigned int>(points), runtime.stream) != 0)
        throw std::runtime_error("CenterPoint inference failed; no detections published");
      cudaCheck(cudaStreamSynchronize(runtime.stream), "complete inference");
      completed = true;
      const double inference_ms = millisecondsSince(inference_start);
      const CenterPoint::InferenceTimings stage_timings = runtime.detector->last_timings();
      problem = timestampProblem(snapshot.stamp, age);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        last_inference_ms_ = inference_ms;
        last_stage_timings_ = stage_timings;
        last_result_stamp_ = snapshot.stamp;
        last_result_age_ = age;
        last_result_delayed_ = std::isfinite(age) && age > max_cloud_age_;
        if (!currentLocked(snapshot, true)) return;
        if (!problem.empty()) { rejectLocked("After inference: " + problem, false); return; }
      }
      const auto output_start = SteadyClock::now();
      dt_msgs::Detection3DArray output;
      jsk_recognition_msgs::BoundingBoxArray boxes;
      std::string visualization_error;
      prepareOutput(snapshot.stamp, *runtime.detector, output, boxes, visualization_error);
      const double output_ms = millisecondsSince(output_start);
      {
        // This short commit prevents a reset from interleaving the generation check and publication.
        // All cloud parsing, TF waits, packing, inference, and box preparation happen outside this lock.
        std::lock_guard<std::mutex> lock(mutex_);
        last_output_preparation_ms_ = output_ms;
        if (!currentLocked(snapshot, true)) return;
        problem = timestampProblem(snapshot.stamp, age);
        last_result_age_ = age;
        last_result_delayed_ = std::isfinite(age) && age > max_cloud_age_;
        if (!problem.empty()) { rejectLocked("Before publication: " + problem, false); return; }
        if (snapshot.time_epoch == last_published_epoch_ && !last_published_stamp_.isZero() &&
            snapshot.stamp <= last_published_stamp_) {
          ++non_increasing_dispatch_skips_;
          statusLocked(diagnostic_msgs::DiagnosticStatus::WARN, "Refusing a non-increasing result timestamp"); return;
        }
        const auto publication_start = SteadyClock::now();
        detections_.publish(output);
        boxes_.publish(boxes);
        last_publication_ms_ = millisecondsSince(publication_start);
        ++successful_;
        last_published_stamp_ = snapshot.stamp;
        last_published_epoch_ = snapshot.time_epoch;
        last_published_age_ = age;
        last_processing_ms_ = millisecondsSince(start);
        last_receipt_to_publication_ms_ = millisecondsSince(snapshot.received);
        if (last_result_delayed_) ++delayed_results_published_;
        visualization_error_ = visualization_error;
        visualization_status_ = visualization_error.empty() ? "ok" : "unavailable";
        uint8_t level = last_result_delayed_ ? diagnostic_msgs::DiagnosticStatus::WARN : diagnostic_msgs::DiagnosticStatus::OK;
        std::string summary = last_result_delayed_
            ? "Published delayed detections with original acquisition timestamp"
            : "Published detections from ten aligned sweeps";
        if (!visualization_error_.empty()) {
          level = diagnostic_msgs::DiagnosticStatus::WARN;
          summary += "; visualization unavailable: " + visualization_error_;
        }
        statusLocked(level, summary);
      }
    } catch (const std::exception& error) {
      if (inference_started && !completed)
        cudaCheck(cudaStreamSynchronize(runtime.stream), "drain failed inference before buffer reuse");
      runtime.detector->nms_pred_.clear();
      std::lock_guard<std::mutex> lock(mutex_);
      if (inference_started && !completed) last_inference_ms_ = millisecondsSince(inference_start);
      if (currentLocked(snapshot, completed)) rejectLocked(error.what());
    }
  }
  void prepareOutput(const ros::Time& stamp, const CenterPoint& detector, dt_msgs::Detection3DArray& output,
                     jsk_recognition_msgs::BoundingBoxArray& boxes, std::string& visualization_error) {
    output.header.frame_id = model_frame_;
    output.header.stamp = stamp;
    boxes.header = output.header;
    boxes.header.frame_id = visualization_frame_;
    for (const auto& box : detector.nms_pred_) {
      if (box.id < 0 || box.id >= 10 || !output_class_enabled_[box.id] ||
          !std::isfinite(box.score) || box.score < score_threshold_ ||
          !std::isfinite(box.x) || !std::isfinite(box.y) || !std::isfinite(box.z) || !std::isfinite(box.rt) ||
          !std::isfinite(box.l) || !std::isfinite(box.w) || !std::isfinite(box.h) ||
          box.l <= 0 || box.w <= 0 || box.h <= 0) continue;
      dt_msgs::Detection3D detection;
      detection.class_id = static_cast<uint8_t>(box.id);
      detection.class_name = kClasses[box.id];
      detection.score = box.score;
      detection.pose.position.x = box.x; detection.pose.position.y = box.y; detection.pose.position.z = box.z;
      // Upstream _second_det_to_nusc_box converts stored rotation to standard z-axis yaw.
      tf2::Quaternion orientation;
      orientation.setRPY(0, 0, -box.rt - kPi / 2.0);
      detection.pose.orientation = tf2::toMsg(orientation);
      detection.dimensions.x = box.l; detection.dimensions.y = box.w; detection.dimensions.z = box.h;
      detection.velocity_valid = std::isfinite(box.vx) && std::isfinite(box.vy);
      if (detection.velocity_valid) { detection.velocity.x = box.vx; detection.velocity.y = box.vy; }
      output.detections.push_back(detection);
    }
    std::stable_sort(output.detections.begin(), output.detections.end(),
        [](const dt_msgs::Detection3D& a, const dt_msgs::Detection3D& b) { return a.score > b.score; });
    try {
      tf2::Transform visualization_from_model;
      visualization_from_model.setIdentity();
      if (visualization_frame_ != model_frame_)
        visualization_from_model = transform(buffer_.lookupTransform(visualization_frame_, model_frame_,
            stamp, ros::Duration(tf_timeout_)));
      for (const auto& detection : output.detections) {
        jsk_recognition_msgs::BoundingBox display;
        display.header = boxes.header;
        display.pose = detection.pose;
        display.dimensions = detection.dimensions;
        if (visualization_frame_ != model_frame_) {
          const auto& position = detection.pose.position;
          const tf2::Vector3 center = visualization_from_model * tf2::Vector3(position.x, position.y, position.z);
          tf2::Quaternion model_orientation;
          tf2::fromMsg(detection.pose.orientation, model_orientation);
          tf2::Quaternion orientation = visualization_from_model.getRotation() * model_orientation;
          if (!std::isfinite(center.x()) || !std::isfinite(center.y()) || !std::isfinite(center.z()) ||
              !std::isfinite(orientation.length2()) || orientation.length2() <= 0.0)
            throw std::runtime_error("Visualization transform produced an invalid box pose");
          orientation.normalize();
          display.pose.position.x = center.x();
          display.pose.position.y = center.y();
          display.pose.position.z = center.z();
          display.pose.orientation = tf2::toMsg(orientation);
        }
        display.label = detection.class_id;
        display.value = detection.score;
        boxes.boxes.push_back(display);
      }
    } catch (const std::exception& error) {
      // Empty arrays clear old boxes without suppressing valid model-frame detections.
      boxes.boxes.clear();
      visualization_error = error.what();
      ROS_WARN_THROTTLE(2.0, "CenterPoint visualization unavailable in %s: %s",
                        visualization_frame_.c_str(), visualization_error.c_str());
    }
  }
  ros::NodeHandle nh_, private_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  ros::Subscriber subscriber_;
  ros::Publisher detections_, boxes_, diagnostics_;
  ros::WallTimer heartbeat_;
  std::mutex mutex_;
  std::condition_variable condition_;
  std::thread worker_;
  bool stopping_ = false, worker_ready_ = false, worker_busy_ = false, rate_waiting_ = false;
  bool next_start_set_ = false;
  SteadyClock::time_point next_start_, last_received_clock_;
  SteadyClock::duration inference_period_ = SteadyClock::duration::zero();
  std::shared_ptr<const Snapshot> pending_;
  std::deque<std::shared_ptr<const Sweep>> cache_;
  std::string worker_error_, model_frame_, fixed_frame_, last_status_, last_source_frame_;
  std::string visualization_frame_, visualization_error_;
  std::string output_classes_description_;
  bool output_class_enabled_[10] = {};
  std::string visualization_status_ = "waiting for first publication";
  std::string last_history_reset_reason_ = "none";
  int sweep_count_ = 10, max_points_ = 300000;
  bool allow_delayed_inputs_ = true, last_result_delayed_ = false;
  double max_sweep_age_, max_sweep_gap_, max_cloud_age_, max_future_, tf_timeout_, max_hz_, score_threshold_;
  double max_tf_speed_, max_tf_translation_slack_, max_tf_angular_speed_, max_tf_rotation_slack_;
  double last_inference_ms_ = 0, last_result_age_ = 0, last_sweep_span_ = 0, last_input_gap_ = 0;
  double last_callback_ms_ = 0, max_callback_ms_ = 0, last_pending_wait_ms_ = 0, last_packing_ms_ = 0;
  double last_receipt_to_dispatch_ms_ = 0;
  double last_output_preparation_ms_ = 0, last_publication_ms_ = 0, last_processing_ms_ = 0;
  double last_receipt_to_publication_ms_ = 0, last_published_age_ = 0;
  double last_input_age_ = std::numeric_limits<double>::quiet_NaN();
  CenterPoint::InferenceTimings last_stage_timings_;
  uint8_t last_level_ = diagnostic_msgs::DiagnosticStatus::WARN;
  uint64_t dropped_ = 0, successful_ = 0, intensity_rejected_ = 0, delayed_results_published_ = 0;
  uint64_t generation_ = 0, received_ = 0, accepted_sweeps_ = 0, complete_snapshots_ = 0;
  uint64_t time_epoch_ = 0, last_dispatched_epoch_ = 0, last_published_epoch_ = 0;
  uint64_t dispatched_snapshots_ = 0, inference_calls_ = 0, pending_replacements_ = 0, rate_limit_skips_ = 0;
  uint64_t invalidated_snapshots_ = 0, invalidated_results_ = 0, non_increasing_dispatch_skips_ = 0;
  uint64_t history_resets_ = 0, observed_input_gaps_ = 0, aged_sweeps_evicted_ = 0;
  size_t last_points_ = 0;
  ros::Time last_input_stamp_, last_pose_stamp_, last_dispatched_stamp_;
  ros::Time last_received_stamp_, last_result_stamp_, last_published_stamp_;
  tf2::Transform last_model_pose_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "centerpoint");
  try {
    DetectorNode node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("CenterPoint startup failed: %s", error.what());
    return 1;
  }
  return 0;
}

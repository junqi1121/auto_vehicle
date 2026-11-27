// Standalone shadow planner. All publishers are private visualization outputs;
// there is deliberately no vehicle-command, active-path, or speed-limit output.
#include <ros/ros.h>
#include <karcher_local_planner/occupancy_grid_collision.hpp>
#include <karcher_local_planner/road_boundary_layer.hpp>
#include <karcher_local_planner/front_path_connector.hpp>
#include <karcher_local_planner/ValidatePath.h>
#include <karcher_local_planner/axle_path.hpp>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <jsk_recognition_msgs/BoundingBoxArray.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace preview {
using Polygon = std::array<Point,4>;
struct Obstacle { Polygon polygon; Point centre; double radius; };
struct Candidate {
  std::vector<Pose> poses, body_poses;
  double offset=0, cost=0, clearance=10;
  double reference_horizon=0, required_horizon=0;
  bool valid=true;
  bool collision=false;
  bool boundary_collision=false;
  bool grid_coverage_warning=false;
  Pose collision_pose;
  Polygon blocking_polygon{};
  int obstacle_index=-1;
  std::string reason="clear";
};
// Hermite offset: match position/slope at both ends. Cubic response builds
// lateral motion sooner; the optional quintic also zeros endpoint curvature.
double blend(double initial, double slope, double target, double length, double s, bool early_response) {
  const double t=clamp(s/length,0,1), a=slope*length, d=target-initial;
  if (early_response) return initial+a*t+(3*d-2*a)*t*t+(-2*d+a)*t*t*t;
  return initial+a*t+(10*d-6*a)*t*t*t+(-15*d+8*a)*t*t*t*t+
         (6*d-3*a)*t*t*t*t*t;
}

class Replanner {
  using Clock=std::chrono::steady_clock;
  ros::NodeHandle nh_, private_{"~"};
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_{tf_};
  ros::Subscriber route_sub_, objects_sub_, odom_sub_, grid_sub_, grid_health_sub_;
  ros::Publisher path_pub_, markers_pub_, status_pub_, valid_pub_, ready_pub_;
  ros::Timer timer_;
  ros::ServiceServer validation_service_;
  Route route_, raw_route_;
  std::vector<Point> source_route_;
  std::vector<Obstacle> obstacles_;
  Clock::time_point objects_received_{}, odom_received_{};
  ros::Time objects_stamp_, odom_stamp_;
  bool route_valid_=false, objects_valid_=false, odom_valid_=false;
  bool inputs_ready_=false;
  bool have_progress_=false, have_selection_=false;
  bool prefer_centre_path_=true;
  bool early_lateral_response_=true;
  bool use_boxes_=true, grid_health_=false;
  std::string obstacle_source_;
  bool use_grid_=false, grid_valid_=false, grid_unknown_is_obstacle_=false;
  bool check_turning_radius_=false;
  bool check_preview_corridor_=false;
  bool outside_grid_is_warning_=false;
  nav_msgs::OccupancyGrid::ConstPtr grid_;
  ObstacleGridMap grid_map_;
  RoadBoundaryLayer boundary_;
  int grid_threshold_=50, max_grid_cells_=500000, max_grid_cell_checks_=6000000;
  mutable std::size_t grid_cell_checks_=0;
  double progress_=0, previous_offset_=0, speed_=0;
  std::string map_, robot_, tracking_;
  double front_join_distance_=1.0, front_join_search_distance_=4.0;
  double collision_start_distance_=5.0;
  double hz_, horizon_, max_horizon_, rejoin_tail_, spacing_, offset_step_, corridor_, roll_in_, roll_speed_;
  double hold_, return_, length_, width_, wheelbase_, side_margin_, front_margin_, rear_margin_;
  double steering_, curvature_tolerance_, max_deviation_, objects_timeout_, odom_timeout_, tf_timeout_;
  double max_global_deviation_, validation_tracking_error_, raw_lo_=0, raw_hi_=0;
  double centre_weight_, transition_weight_, curvature_weight_, clearance_weight_, switch_margin_;
  int count_, max_obstacles_, max_points_, smoothing_iterations_;

  bool fresh(Clock::time_point received, ros::Time stamp, double timeout) const {
    if (received==Clock::time_point{} ||
        std::chrono::duration<double>(Clock::now()-received).count()>timeout) return false;
    if (!stamp.isZero()) {
      const double age=(ros::Time::now()-stamp).toSec();
      if (age>timeout || age < -0.2) return false;
    }
    return true;
  }
  void requireInputs() const {
    // The saved global route is static geometry, not a sensor heartbeat.
    if (!route_valid_) throw std::runtime_error("waiting for valid global route");
    if (use_boxes_ && (!objects_valid_ || !fresh(objects_received_,objects_stamp_,objects_timeout_)))
      throw std::runtime_error("waiting for fresh obstacle array");
    if (use_grid_ && (!grid_valid_ || !grid_ || !grid_health_))
      throw std::runtime_error("waiting for valid obstacle grid");
    if (!boundary_.ready()) throw std::runtime_error("waiting for valid road boundary layer");
    if (!odom_valid_ || !fresh(odom_received_,odom_stamp_,odom_timeout_))
      throw std::runtime_error("waiting for fresh odometry");
  }
  void prepareRawWindow(Point robot) {
    const auto p=raw_route_.project(robot);
    if (!std::isfinite(p.distance)) throw std::runtime_error("original global route unavailable");
    const double window=2*max_horizon_+length_+max_global_deviation_;
    raw_lo_=std::max(0.0,p.s-window); raw_hi_=p.s+window;
  }
  geometry_msgs::TransformStamped transform(const std::string& source,ros::Time stamp=ros::Time(0)) {
    const auto t=tf_.lookupTransform(map_,source,stamp);
    if (!t.header.stamp.isZero()) {
      const double age=(ros::Time::now()-t.header.stamp).toSec();
      if (age>tf_timeout_ || age < -0.2) throw std::runtime_error("stale TF: "+source);
    }
    return t;
  }
  geometry_msgs::PoseStamped mapped(geometry_msgs::PoseStamped input) {
    input.header.frame_id=frame(input.header.frame_id);
    if (input.header.frame_id.empty()) throw std::runtime_error("missing input frame");
    if (!finite({input.pose.position.x,input.pose.position.y}) ||
        !std::isfinite(input.pose.position.z)) throw std::runtime_error("nonfinite pose");
    yaw(input.pose.orientation);
    if (input.header.frame_id==map_) return input;
    geometry_msgs::PoseStamped result;
    tf2::doTransform(input,result,transform(input.header.frame_id));
    if (!finite({result.pose.position.x,result.pose.position.y}))
      throw std::runtime_error("nonfinite transformed pose");
    return result;
  }
  void routeCallback(const nav_msgs::Path::ConstPtr& msg) {
    route_valid_=false;
    try {
      if (msg->poses.size()<2 || msg->poses.size()>50000)
        throw std::runtime_error("invalid route point count");
      Route incoming;
      for (auto pose:msg->poses) {
        if (pose.header.frame_id.empty()) pose.header=msg->header;
        const auto output=mapped(pose);
        Point p{output.pose.position.x,output.pose.position.y};
        if (incoming.p.empty() || norm(p-incoming.p.back())>0.001) incoming.p.push_back(p);
      }
      if (incoming.p.size()<2) throw std::runtime_error("route has no length");
      bool same=source_route_.size()==incoming.p.size();
      if (same) for (std::size_t i=0; i<incoming.p.size(); ++i)
        if (norm(source_route_[i]-incoming.p[i])>0.001) { same=false; break; }
      // The route publisher repeats an unchanged saved route at 2 Hz. Reuse
      // its prepared geometry rather than resmoothing it on every message.
      if (same) { route_valid_=true; return; }
      incoming.measure();
      // Smooth the reference once on receipt, preserving endpoints. Candidates
      // are checked AFTER every geometric operation; there is no unchecked
      // post-selection smoothing or stitching.
      Route dense;
      for (double s=0; s<incoming.s.back(); s+=spacing_) {
        if (dense.p.size()>20000) throw std::runtime_error("route too long");
        dense.p.push_back(incoming.at(s).p);
      }
      dense.p.push_back(incoming.p.back());
      const auto original=dense.p;
      for (int iteration=0; iteration<smoothing_iterations_; ++iteration) {
        auto next=dense.p;
        for (std::size_t i=1; i+1<dense.p.size(); ++i)
          next[i]=dense.p[i]+(original[i]-dense.p[i])*0.15+
                  (dense.p[i-1]+dense.p[i+1]-dense.p[i]*2.0)*0.35;
        dense.p.swap(next);
      }
      std::vector<Point> unique;
      for (const auto p:dense.p) {
        if (!finite(p)) throw std::runtime_error("invalid smoothed reference");
        if (unique.empty() || norm(p-unique.back())>0.001) unique.push_back(p);
      }
      if (unique.size()<2) throw std::runtime_error("smoothed route has no length");
      dense.p.swap(unique);
      dense.measure();
      bool changed=route_.p.size()!=dense.p.size();
      if (!changed) for (std::size_t i=0; i<dense.p.size(); ++i)
        if (norm(route_.p[i]-dense.p[i])>0.01) { changed=true; break; }
      if (changed) { have_progress_=false; have_selection_=false; }
      source_route_=incoming.p;
      raw_route_=incoming; // Original, measured polyline before any smoothing.
      route_=std::move(dense); route_valid_=true;
    } catch (const std::exception& e) { ROS_WARN_THROTTLE(2,"Rollout route: %s",e.what()); }
  }
  void objectsCallback(const jsk_recognition_msgs::BoundingBoxArray::ConstPtr& msg) {
    objects_received_=Clock::now(); objects_stamp_=msg->header.stamp; objects_valid_=false;
    obstacles_.clear();
    try {
      if (msg->boxes.size()>static_cast<std::size_t>(max_obstacles_))
        throw std::runtime_error("obstacle limit exceeded; refusing to drop objects");
      for (const auto& box:msg->boxes) {
        if (!std::isfinite(box.dimensions.x) || box.dimensions.x<=0 ||
            !std::isfinite(box.dimensions.y) || box.dimensions.y<=0)
          throw std::runtime_error("invalid obstacle dimensions");
        geometry_msgs::PoseStamped pose;
        pose.header=box.header;
        if (pose.header.frame_id.empty()) pose.header=msg->header;
        if (!fresh(objects_received_,pose.header.stamp,objects_timeout_))
          throw std::runtime_error("stale obstacle box");
        pose.pose=box.pose;
        const auto output=mapped(pose);
        Obstacle obstacle;
        obstacle.centre={output.pose.position.x,output.pose.position.y};
        obstacle.radius=0.5*std::hypot(box.dimensions.x,box.dimensions.y);
        obstacle.polygon=rectangle({obstacle.centre,yaw(output.pose.orientation)},
            box.dimensions.x/2,box.dimensions.x/2,box.dimensions.y/2);
        obstacles_.push_back(obstacle);
      }
      objects_valid_=true;  // A fresh EMPTY array is a valid clear scene.
    } catch (const std::exception& e) { ROS_WARN_THROTTLE(2,"Rollout obstacles: %s",e.what()); }
  }
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    odom_received_=Clock::now(); odom_stamp_=msg->header.stamp;
    speed_=std::hypot(msg->twist.twist.linear.x,msg->twist.twist.linear.y);
    odom_valid_=std::isfinite(speed_);
  }
  void gridCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    grid_valid_=false;
    try {
      const auto& info=msg->info;
      if (msg->header.stamp.isZero()) throw std::runtime_error("grid stamp is zero");
      geometry_msgs::PoseStamped origin;
      origin.header=msg->header; origin.header.frame_id=frame(origin.header.frame_id);
      origin.pose=info.origin;
      if (origin.header.frame_id.empty() || !finite({origin.pose.position.x,origin.pose.position.y}) ||
          !std::isfinite(origin.pose.position.z)) throw std::runtime_error("invalid grid origin/frame");
      yaw(origin.pose.orientation);
      if (origin.header.frame_id!=map_) {
        // Freeze the grid in map at acquisition time, never at the latest pose.
        const auto t=tf_.lookupTransform(map_,origin.header.frame_id,origin.header.stamp,ros::Duration(0.05));
        geometry_msgs::PoseStamped mapped_origin;
        tf2::doTransform(origin,mapped_origin,t); origin=mapped_origin;
      }
      yaw(origin.pose.orientation);
      tf2::Quaternion q; tf2::fromMsg(origin.pose.orientation,q); q.normalize();
      double roll,pitch,heading; tf2::Matrix3x3(q).getRPY(roll,pitch,heading);
      if (!finite({origin.pose.position.x,origin.pose.position.y}) ||
          !std::isfinite(heading) || std::abs(roll)>0.001 || std::abs(pitch)>0.001)
        throw std::runtime_error("grid plane is tilted or transformed origin is invalid");
      grid_map_.assign(msg,{{origin.pose.position.x,origin.pose.position.y},heading},
                       max_grid_cells_,grid_threshold_);
      grid_=msg; grid_valid_=true;
    } catch (const std::exception& e) { ROS_WARN_THROTTLE(2,"Rollout obstacle grid: %s",e.what()); }
  }
  void layersCallback(const karcher_local_planner::ObstacleGridLayers::ConstPtr& msg) {
    grid_valid_=false;
    try {
      boundary_.assign(*msg,max_grid_cells_,grid_threshold_);
      nav_msgs::OccupancyGrid::ConstPtr combined(new nav_msgs::OccupancyGrid(msg->grid));
      gridCallback(combined);
    } catch (const std::exception& e) {
      boundary_.invalidate(); ROS_WARN_THROTTLE(2,"Rollout boundary grid: %s",e.what());
    }
  }
  void gridHealthCallback(const std_msgs::Bool::ConstPtr& msg) {
    grid_health_=msg->data;
  }
  int gridCollision(const Polygon& body, Polygon& blocking) const {
    if (!use_grid_) return 0;
    return grid_map_.check(body,blocking,grid_cell_checks_,max_grid_cell_checks_,
                           grid_threshold_,grid_unknown_is_obstacle_,outside_grid_is_warning_);
  }
  double nominalCurvatureLimit() const {
    return std::sin(steering_*PI/180)/wheelbase_;
  }
  Candidate generateRear(const Projection& projection, const Pose& robot, double offset) const {
    Candidate result; result.offset=offset;
    // Short entries move aside sooner, but blindly shortening every offset
    // creates infeasible turns. Zero-slope cubic/quintic profiles have peak
    // |y''| <= 6*|lateral change|/entry^2. Use this displacement allowance;
    // actual heading, reference curvature and every footprint are still checked.
    const double max_k=nominalCurvatureLimit();
    const double curvature_entry=std::sqrt(6*std::abs(offset-projection.lateral)/max_k);
    const double in=std::max({roll_in_,roll_speed_*speed_,curvature_entry});
    const double back=std::max(return_,std::sqrt(6*std::abs(offset)/max_k));
    // Extend each bypass independently. Keep a short reference tail after the
    // return, rather than truncating the manoeuvre at the normal preview end.
    const bool bypass=std::abs(offset)>1e-6;
    result.required_horizon=bypass ? in+hold_+back+rejoin_tail_ : in;
    const double requested=std::max(horizon_,result.required_horizon);
    const double remaining=std::max(0.0,route_.s.back()-projection.s);
    const double available=std::min({requested,max_horizon_,remaining});
    result.reference_horizon=available;
    // A ceiling or a true route endpoint can still prevent a complete bypass.
    // Never squeeze the turns, discard the return, or append an unchecked tail.
    if (bypass && available+1e-8<result.required_horizon) {
      result.valid=false;
      std::ostringstream reason; reason.precision(2);
      reason<<std::fixed<<"insufficient bypass/return distance: required="<<result.required_horizon
            <<"m max_horizon="<<max_horizon_<<"m remaining_route="<<remaining<<"m";
      result.reason=reason.str(); return result;
    }
    const double heading_error=wrap(robot.heading-projection.heading);
    const double slope=std::tan(clamp(heading_error,-PI/3,PI/3));
    if (available<0.001) {
      result.valid=false; result.reason="route endpoint"; return result;
    }
    // Use integer-indexed, evenly spaced samples INCLUDING the endpoint.
    // Accumulating 0.2 in a floating-point loop can land infinitesimally
    // below the horizon and then append an almost-duplicate endpoint.
    const int segments=static_cast<int>(std::ceil(available/spacing_));
    if (segments+1>max_points_) {
      result.valid=false; result.reason="path point budget exceeded"; return result;
    }
    for (int sample=0; sample<=segments; ++sample) {
      const double distance=available*sample/segments;
      Pose p=route_.at(projection.s+distance);
      double lateral=offset;
      if (distance<in) lateral=blend(projection.lateral,slope,offset,in,distance,early_lateral_response_);
      else if (distance>in+hold_)
        lateral=blend(offset,0,0,back,distance-in-hold_,early_lateral_response_);
      p.p=p.p+Point{-std::sin(p.heading),std::cos(p.heading)}*lateral;
      result.poses.push_back(p);
    }
    if (result.poses.size()<3) { result.valid=false; result.reason="route endpoint"; return result; }
    for (std::size_t i=0; i<result.poses.size(); ++i) {
      const std::size_t a=(i==0 ? 0:i-1), b=std::min(i+1,result.poses.size()-1);
      const Point v=result.poses[b].p-result.poses[a].p;
      result.poses[i].heading=std::atan2(v.y,v.x);
    }
    // Include the actual starting pose in footprint and heading-rate checks.
    result.poses.front()=robot;
    return result;
  }
  Candidate generate(const Projection& projection,const Pose& rear,const Pose& front,double offset) const {
    auto candidate=generateRear(projection,rear,offset);
    if (!candidate.valid) return candidate;
    try {
      const auto connected=connectFrontToRollout(candidate.poses,front,front_join_distance_,
          front_join_search_distance_,spacing_,max_points_);
      candidate.poses=connected.poses;
    } catch (const std::exception& error) {
      candidate.valid=false; candidate.reason=error.what();
    }
    return candidate;
  }
  Polygon footprint(const Pose& p) const {
    // Published/retained paths are FRONT-reference geometric paths, including
    // the connector. Never apply this rectangle at the raw rear rollout pose.
    // Front padding is independent of lateral clearance.
    return rectangle(p,(length_-wheelbase_)/2+front_margin_,
                     (length_+wheelbase_)/2+rear_margin_,width_/2+side_margin_);
  }
  void evaluate(Candidate& candidate, const Projection& projection, double collision_start=0,
                const Point* measured_rear=nullptr, double boundary_start=0) const {
    if (!candidate.valid) return;
    try {
    if (candidate.poses.empty()) throw std::runtime_error("empty axle path");
    const auto first=candidate.poses.front();
    const Point rear=measured_rear ? *measured_rear :
        first.p-Point{std::cos(first.heading),std::sin(first.heading)}*wheelbase_;
    AxlePath axles(rear,first.p,wheelbase_);
    Pose previous_body=axles.pose();
    candidate.body_poses.clear();
    double curvature_cost=0, previous_k=0, travelled=0;
    // New and retained paths share this evaluator. Hard radius rejection is
    // optional; smoothness costs and swept collision checks always remain.
    const double nominal_max_k=nominalCurvatureLimit();
    const double max_k=nominal_max_k*(1.0+curvature_tolerance_);
    const double radius=std::hypot((length_+wheelbase_)/2+rear_margin_,width_/2+side_margin_);
    for (std::size_t i=0; i<candidate.poses.size(); ++i) {
      double step=0, turn=0;
      if (i) {
        step=norm(candidate.poses[i].p-candidate.poses[i-1].p);
        turn=wrap(candidate.poses[i].heading-candidate.poses[i-1].heading);
        const double k=std::abs(turn)/std::max(step,0.001);
        if (step<0.001) {
          candidate.valid=false; candidate.collision=false; candidate.boundary_collision=false; candidate.reason="invalid/duplicate path segment"; return;
        }
        if (check_turning_radius_ && k>max_k) {
          std::ostringstream reason;
          reason.precision(3);
          reason<<std::fixed<<"turning radius: s="<<travelled+step<<"m k="<<k
                <<" limit="<<max_k<<" nominal_limit="<<nominal_max_k
                <<" tolerance="<<curvature_tolerance_<<" step="<<step<<"m";
          candidate.valid=false; candidate.collision=false; candidate.boundary_collision=false; candidate.reason=reason.str(); return;
        }
        curvature_cost+=k*k*step+0.1*std::abs(k-previous_k);
        previous_k=k; travelled+=step;
      }
      // Sweep translation AND rotation, including the starting footprint.
      const int samples=std::max(1,static_cast<int>(std::ceil(std::max(step/0.15,std::abs(turn)/0.025))));
      for (int sample=1; sample<=samples; ++sample) {
        Pose pose=candidate.poses[i];
        if (i) {
          const double t=static_cast<double>(sample)/samples;
          pose.p=candidate.poses[i-1].p+(pose.p-candidate.poses[i-1].p)*t;
          pose.heading=candidate.poses[i-1].heading+turn*t;
        }
        const Pose next_body=axles.advance(pose.p);
        const double body_turn=wrap(next_body.heading-previous_body.heading);
        const int body_samples=std::max(1,static_cast<int>(std::ceil(std::abs(body_turn)/0.025)));
        for (int body_sample=1;body_sample<=body_samples;++body_sample) {
          const double body_t=static_cast<double>(body_sample)/body_samples;
          pose.p=previous_body.p+(next_body.p-previous_body.p)*body_t;
          pose.heading=previous_body.heading+body_turn*body_t;
          const auto original=raw_route_.project(pose.p,raw_lo_,raw_hi_);
          // Distance to a polyline is 1-Lipschitz. Include one sampling step
          // to bound the entire preceding segment, not just sampled endpoints.
          if (original.distance+step/samples>max_global_deviation_+1e-8) {
            candidate.valid=false; candidate.collision=false; candidate.boundary_collision=false;
            std::ostringstream reason; reason.precision(2);
            reason<<std::fixed<<"global path deviation: "<<original.distance
                  <<"m limit="<<max_global_deviation_<<"m";
            candidate.reason=reason.str(); return;
          }
          const double along=travelled-step+step*sample/samples;
          const Polygon body=footprint(pose);
          // Optional assumed corridor: retain the visual guide but disable this
          // rejection by default. Original-global bounds and obstacles remain.
          if (check_preview_corridor_) {
            for (const auto corner:body) {
              const auto p=route_.project(corner,std::max(0.0,projection.s+travelled-8),
                                         projection.s+travelled+8);
              if (p.distance>corridor_) {
                candidate.valid=false; candidate.collision=false; candidate.boundary_collision=false; candidate.reason="outside preview corridor"; return;
              }
            }
          }
          // Geometry and enabled corridor checks cover the whole path. Obstacle overlap
          // and clearance scoring skip the configured prefix (measured in metres
          // along the front-reference curve, not as a spatial obstacle mask).
          // A mapped road edge is a route constraint, never a near-field
          // LiDAR exemption. Skip only the already-traversed retained prefix.
          if (along+1e-8>=boundary_start) {
            Polygon boundary_cell;
            const int boundary_result=boundary_.check(body,boundary_cell,grid_cell_checks_,
                                                      max_grid_cell_checks_,grid_threshold_,outside_grid_is_warning_);
            if (boundary_result==2 && outside_grid_is_warning_) {
              candidate.grid_coverage_warning=true;
              ROS_WARN_THROTTLE(2.0,"Planning footprint outside road boundary grid: checking covered cells only; immediate collision monitor remains strict");
            } else if (boundary_result) {
              candidate.valid=false;
              if (boundary_result==2) { candidate.collision=false; candidate.boundary_collision=false; candidate.reason="outside road boundary grid"; return; }
              if (!candidate.boundary_collision) {
                candidate.collision=true; candidate.boundary_collision=true;
                candidate.collision_pose=pose; candidate.blocking_polygon=boundary_cell;
                candidate.reason="road boundary";
              }
              // Finish geometry validation before classifying this route as
              // obstacle-only. A later TF/geometry failure must still block A.
              continue;
            }
          }
          if (along+1e-8<collision_start || candidate.collision) continue;
          Polygon blocking;
          const int grid_result=gridCollision(body,blocking);
          if (grid_result==2 && outside_grid_is_warning_) {
            candidate.grid_coverage_warning=true;
            ROS_WARN_THROTTLE(2.0,"Planning footprint outside obstacle grid: checking covered cells only; immediate collision monitor remains strict");
          } else if (grid_result) {
            candidate.valid=false;
            if (grid_result==2) { candidate.collision=false; candidate.boundary_collision=false; candidate.reason="outside obstacle grid"; return; }
            candidate.collision=true; candidate.collision_pose=pose;
            candidate.blocking_polygon=blocking;
            const Point centre=(blocking[0]+blocking[2])*0.5;
            std::ostringstream reason; reason.precision(2);
            reason<<std::fixed<<"grid collision: s="<<travelled-step+step*sample/samples
                  <<"m map=("<<centre.x<<","<<centre.y<<")";
            candidate.reason=reason.str();
            if (!boundary_.enabled()) return;
            continue; // Finish the boundary/geometry sweep before allowing hold-A.
          }
          for (std::size_t obstacle_index=0; use_boxes_ && obstacle_index<obstacles_.size(); ++obstacle_index) {
            const auto& obstacle=obstacles_[obstacle_index];
            if (norm(pose.p-obstacle.centre)>radius+obstacle.radius+3) continue;
            const double gap=separation(body,obstacle.polygon);
            candidate.clearance=std::min(candidate.clearance,gap);
            if (gap<=0) {
              candidate.valid=false; candidate.collision=true;
              candidate.collision_pose=pose; candidate.obstacle_index=obstacle_index;
              candidate.blocking_polygon=obstacle.polygon;
              const double t=static_cast<double>(sample)/samples;
              std::ostringstream reason; reason.precision(2);
              reason<<std::fixed<<"collision: s="<<travelled-step+step*t
                    <<"m box="<<obstacle_index<<" map=("<<obstacle.centre.x
                    <<","<<obstacle.centre.y<<")";
              candidate.reason=reason.str();
              if (!boundary_.enabled()) return;
              break; // Continue checking the remainder for non-overridable constraints.
            }
          }
        } // interpolated body rotation
        previous_body=next_body;
      }
      candidate.body_poses.push_back(axles.pose());
    }
    if (candidate.valid && candidate.grid_coverage_warning)
      candidate.reason="warning: planning path extends outside local grid; covered cells checked only";
    candidate.cost=centre_weight_*std::abs(candidate.offset)+
        transition_weight_*(have_selection_ ? std::abs(candidate.offset-previous_offset_):0)+
        curvature_weight_*curvature_cost/std::max(travelled,0.1)+
        clearance_weight_/(0.2+candidate.clearance);
    } catch (const std::exception& e) { candidate.valid=false; candidate.collision=false; candidate.boundary_collision=false; candidate.reason=e.what(); }
  }
  bool validatePath(karcher_local_planner::ValidatePath::Request& request,
                    karcher_local_planner::ValidatePath::Response& response) {
    response.valid=false; response.inputs_valid=false; response.obstacle=false;
    grid_cell_checks_=0;
    try {
      requireInputs();
      const auto& input=request.path;
      if (frame(input.header.frame_id)!=map_ || input.poses.size()<2 ||
          input.poses.size()>static_cast<std::size_t>(max_points_))
        throw std::runtime_error("invalid retained path frame/count");
      Candidate retained;
      Route geometry;
      for (const auto& pose:input.poses) {
        if (!pose.header.frame_id.empty() && frame(pose.header.frame_id)!=map_)
          throw std::runtime_error("mixed retained path frames");
        Point p{pose.pose.position.x,pose.pose.position.y};
        if (!finite(p) || !std::isfinite(pose.pose.position.z) ||
            (!geometry.p.empty() && norm(p-geometry.p.back())<0.001))
          throw std::runtime_error("invalid/duplicate retained path point");
        retained.poses.push_back({p,yaw(pose.pose.orientation)});
        geometry.p.push_back(p);
      }
      geometry.measure();
      if (geometry.s.back()>2*max_horizon_) throw std::runtime_error("retained path exceeds length budget");
      const auto t=transform(tracking_);
      const Pose robot{{t.transform.translation.x,t.transform.translation.y},yaw(t.transform.rotation)};
      if (!finite(robot.p)) throw std::runtime_error("invalid robot TF");
      prepareRawWindow(robot.p);
      const auto remaining=geometry.project(robot.p,0,geometry.s.back(),robot.heading,true);
      if (remaining.distance>validation_tracking_error_)
        throw std::runtime_error("vehicle too far from retained path / wrong heading");
      const auto current=route_.project(robot.p,0,route_.s.back(),robot.heading,true);
      if (!std::isfinite(current.distance)) throw std::runtime_error("cannot associate current pose to route");
      const auto rear_tf=transform(robot_,t.header.stamp);
      const Point rear{rear_tf.transform.translation.x,rear_tf.transform.translation.y};
      Candidate actual; actual.poses.push_back(robot);
      evaluate(actual,current,collision_start_distance_,&rear);
      const bool current_boundary=actual.boundary_collision;
      if (!actual.valid && !current_boundary)
        throw std::runtime_error("current footprint: "+actual.reason);
      const auto start=route_.project(retained.poses.front().p,0,route_.s.back(),
                                      retained.poses.front().heading,true);
      if (!std::isfinite(start.distance)) throw std::runtime_error("cannot associate retained path to route");
      // Apply the same near-field obstacle skip from the CURRENT vehicle's
      // projected front position, including for committed and global-join
      // windows. A zero setting restores the old 0.15 m overlap allowance.
      const double collision_start=collision_start_distance_>0 ?
          remaining.s+collision_start_distance_ : std::max(0.0,remaining.s-0.15);
      const bool starts_here=norm(retained.poses.front().p-robot.p)<0.05;
      evaluate(retained,start,collision_start,starts_here ? &rear : nullptr,
               std::max(0.0,remaining.s-0.15));
      requireInputs(); // Never approve a result that expired during computation.
      response.valid=retained.valid && !current_boundary;
      response.reason=current_boundary && retained.valid ? "current footprint: road boundary" : retained.reason;
      if (response.valid && actual.grid_coverage_warning && !retained.grid_coverage_warning)
        response.reason=actual.reason;
      // Known LiDAR/boundary contacts can be bypassed only after all remaining
      // geometry and input checks have succeeded. Normal planning still rejects them.
      response.obstacle=retained.collision || (current_boundary && retained.valid);
      response.inputs_valid=retained.valid || retained.collision;
    } catch (const std::exception& e) { response.reason=e.what(); }
    response.checked_at=ros::Time::now();
    return true;
  }
  nav_msgs::Path path(const std::vector<Pose>& poses) const {
    nav_msgs::Path output;
    output.header.frame_id=map_; output.header.stamp=ros::Time::now();
    for (const auto& p:poses) {
      geometry_msgs::PoseStamped pose;
      pose.header=output.header;
      pose.pose.position.x=p.p.x; pose.pose.position.y=p.p.y;
      pose.pose.position.z=0; // Geometry only. Never encode speed in z.
      tf2::Quaternion q; q.setRPY(0,0,p.heading);
      pose.pose.orientation=tf2::toMsg(q);
      output.poses.push_back(pose);
    }
    return output;
  }
  visualization_msgs::Marker marker(int id, const std::string& ns,
      double r,double g,double b,double width=0.06) const {
    visualization_msgs::Marker m;
    m.header.frame_id=map_; m.header.stamp=ros::Time::now(); m.ns=ns; m.id=id;
    m.type=visualization_msgs::Marker::LINE_STRIP; m.action=visualization_msgs::Marker::ADD;
    m.pose.orientation.w=1; m.scale.x=width;
    m.color.r=r; m.color.g=g; m.color.b=b; m.color.a=0.9;
    m.lifetime=ros::Duration(2.0/hz_+0.5);
    return m;
  }
  void append(visualization_msgs::Marker& m, Point p) const {
    geometry_msgs::Point q; q.x=p.x; q.y=p.y; q.z=0.08; m.points.push_back(q);
  }
  void publish(const std::vector<Candidate>& candidates, int selected,
               const Projection* projection, const std::string& reason, double ms) {
    visualization_msgs::MarkerArray display;
    auto clear=marker(0,"reset",0,0,0);
    clear.action=visualization_msgs::Marker::DELETEALL; display.markers.push_back(clear);
    for (std::size_t i=0; i<candidates.size(); ++i) {
      const auto& c=candidates[i];
      const bool chosen=static_cast<int>(i)==selected;
      auto m=marker(i,"candidates",c.valid?0.2:1.0,c.valid?0.8:0.15,chosen?1.0:0.1,
                    chosen?0.14:0.045);
      for (const auto& p:c.poses) append(m,p.p);
      display.markers.push_back(m);
      if (c.collision) {
        auto hit=marker(i,"first_collision_footprint",1,0,0,0.10);
        const auto body=footprint(c.collision_pose);
        for (int j=0; j<=4; ++j) append(hit,body[j%4]);
        display.markers.push_back(hit);
        auto obstacle=marker(i,"blocking_obstacle",1,0.55,0,0.12);
        const auto& polygon=c.blocking_polygon;
        for (int j=0; j<=4; ++j) append(obstacle,polygon[j%4]);
        display.markers.push_back(obstacle);
      }
      if (!c.poses.empty()) {
        auto label=marker(i,"labels",1,1,1);
        label.type=visualization_msgs::Marker::TEXT_VIEW_FACING; label.scale.z=0.50;
        label.pose.position.x=c.poses[c.poses.size()/2].p.x;
        label.pose.position.y=c.poses[c.poses.size()/2].p.y; label.pose.position.z=0.5;
        // Keep RViz readable; numerical diagnostics remain in the status topic.
        label.text=c.reason.substr(0,c.reason.find(':')); display.markers.push_back(label);
      }
    }
    if (projection) {
      double display_horizon=horizon_;
      for (const auto& candidate:candidates)
        if (!candidate.poses.empty()) display_horizon=std::max(display_horizon,candidate.reference_horizon);
      for (int side=-1; side<=1; ++side) {
        auto m=marker(side+1,"reference_and_corridor",side==0?1:0.6,side==0?1:0.3,1);
        const double end=std::min(route_.s.back(),projection->s+display_horizon);
        for (double s=std::max(0.0,projection->s-5); s<=end; s+=spacing_) {
          const Pose p=route_.at(s);
          append(m,p.p+Point{-std::sin(p.heading),std::cos(p.heading)}*(side*corridor_));
        }
        display.markers.push_back(m);
      }
    }
    if (selected>=0) {
      const auto& chosen=candidates[selected];
      // Show the exact padded rectangles used by the shadow collision checks.
      auto boxes=marker(0,"selected_footprints",0,0.8,1,0.025);
      boxes.type=visualization_msgs::Marker::LINE_LIST;
      double distance=1,along=0;
      for (std::size_t i=0; i<chosen.poses.size(); ++i) {
        if (i) {
          const double step=norm(chosen.poses[i].p-chosen.poses[i-1].p);
          distance+=step; along+=step;
        }
        if (along+1e-8<collision_start_distance_ || distance<1) continue;
        distance=0;
        const auto body=footprint(chosen.body_poses.at(i));
        for (int j=0; j<4; ++j) { append(boxes,body[j]); append(boxes,body[(j+1)%4]); }
      }
      display.markers.push_back(boxes);
    }
    markers_pub_.publish(display);
    path_pub_.publish(path(selected>=0 ? candidates[selected].poses:std::vector<Pose>{}));
    std_msgs::Bool valid; valid.data=selected>=0; valid_pub_.publish(valid);
    valid.data=inputs_ready_; ready_pub_.publish(valid);
    std_msgs::String status;
    std::ostringstream text;
    text<<"PREVIEW ONLY; planning_frame="<<robot_<<"; tracking_frame="<<tracking_<<"; "<<reason<<"; candidates="<<candidates.size()<<"; selected="<<selected;
    if (selected>=0) text<<"; offset_m="<<candidates[selected].offset
                        <<"; cost="<<candidates[selected].cost
                        <<"; selected_horizon_m="<<candidates[selected].reference_horizon
                        <<"; grid_coverage_warning="<<candidates[selected].grid_coverage_warning
                        <<"; validation="<<candidates[selected].reason;
    else for (const auto& candidate:candidates)
      text<<"; [offset="<<candidate.offset<<" "<<candidate.reason<<"]";
    text<<"; collision_start_distance_m="<<collision_start_distance_
        <<"; base_horizon_m="<<horizon_<<"; max_horizon_m="<<max_horizon_<<"; horizons_m=[";
    for (std::size_t i=0; i<candidates.size(); ++i) {
      if (i) text<<",";
      text<<candidates[i].offset<<":"<<candidates[i].reference_horizon;
    }
    text<<"]"<<"; curvature_tolerance="<<curvature_tolerance_
        <<"; nominal_curvature_limit="<<nominalCurvatureLimit()
        <<"; turning_radius_check="<<(check_turning_radius_ ? "enabled" : "disabled")
        <<"; preview_corridor_check="<<(check_preview_corridor_ ? "enabled" : "disabled")
        <<"; outside_grid_policy="<<(outside_grid_is_warning_ ? "warning" : "reject");
    if (check_turning_radius_)
      text<<"; accepted_curvature_limit="<<nominalCurvatureLimit()*(1.0+curvature_tolerance_);
    text<<"; obstacle_source="<<obstacle_source_<<"; occupied_cells="<<grid_map_.occupiedCount()<<"; grid_enabled="<<use_grid_<<"; road_boundary_enabled="<<boundary_.enabled()
        <<"; boundary_cells="<<boundary_.occupiedCount()<<"; grid_cell_checks="<<grid_cell_checks_
        <<"; compute_ms="<<ms; status.data=text.str(); status_pub_.publish(status);
  }
  void tick(const ros::TimerEvent&) {
    inputs_ready_=false;
    grid_cell_checks_=0;
    const auto start=Clock::now();
    const auto elapsed=[&]() { return std::chrono::duration<double,std::milli>(Clock::now()-start).count(); };
    try {
      requireInputs();
      const auto t=transform(robot_);
      Pose robot{{t.transform.translation.x,t.transform.translation.y},yaw(t.transform.rotation)};
      const auto front_tf=transform(tracking_,t.header.stamp);
      const Pose front{{front_tf.transform.translation.x,front_tf.transform.translation.y},
                       yaw(front_tf.transform.rotation)};
      if (!finite(robot.p) || !finite(front.p)) throw std::runtime_error("invalid robot TF");
      inputs_ready_=true;
      prepareRawWindow(front.p);
      const double lo=have_progress_ ? std::max(0.0,progress_-5):0;
      const double hi=have_progress_ ? progress_+30:route_.s.back();
      const auto projection=route_.project(robot.p,lo,hi,robot.heading,true);
      if (projection.distance>max_deviation_) throw std::runtime_error("off reference route / wrong heading");
      progress_=projection.s; have_progress_=true;
      const auto front_projection=route_.project(front.p,std::max(0.0,projection.s-5),
          projection.s+wheelbase_+30,front.heading,true);
      if (front_projection.distance>max_deviation_)
        throw std::runtime_error("front axle off reference route / wrong heading");
      std::vector<Candidate> candidates;
      int best=-1, previous=-1;
      for (int i=0; i<count_; ++i) {
        candidates.push_back(generate(projection,robot,front,(i-count_/2)*offset_step_));
        auto& candidate=candidates.back(); evaluate(candidate,front_projection,collision_start_distance_,&robot.p);
        if (!candidate.valid) continue;
        if (best<0 || candidate.cost<candidates[best].cost) best=i;
        if (have_selection_ && std::abs(candidate.offset-previous_offset_)<1e-6) previous=i;
      }
      // The recorded reference is the preferred route. Only choose an offset
      // when the centre candidate fails the SAME collision/geometry checks.
      // Centre preference must take priority over side-path switching inertia.
      const int centre=count_/2;
      const bool centre_preferred=prefer_centre_path_ && candidates[centre].valid;
      if (centre_preferred)
        best=centre;
      else if (previous>=0 && best>=0 && candidates[previous].cost<=candidates[best].cost+switch_margin_)
        best=previous;
      if (best>=0) { previous_offset_=candidates[best].offset; have_selection_=true; }
      publish(candidates,best,&projection,centre_preferred?"centre path preferred":
              (best>=0?"valid candidate":"NO VALID PATH"),elapsed());
    } catch (const std::exception& e) {
      have_selection_=false;
      publish({},-1,nullptr,e.what(),elapsed());
      ROS_WARN_THROTTLE(2,"Rollout preview: %s",e.what());
    }
  }
public:
  Replanner() {
    private_.param<std::string>("map_frame",map_,"map");
    private_.param<std::string>("robot_frame",robot_,"base_link");
    private_.param<std::string>("tracking_frame",tracking_,"front_link");
    private_.param("prefer_centre_path",prefer_centre_path_,true);
    private_.param("early_lateral_response",early_lateral_response_,true);
    private_.param("use_obstacle_grid",use_grid_,false);
    private_.param<std::string>("obstacle_source",obstacle_source_,use_grid_ ? "both" : "boxes");
    if (obstacle_source_!="grid" && obstacle_source_!="boxes" && obstacle_source_!="both")
      throw std::runtime_error("obstacle_source must be grid, boxes or both");
    use_grid_=obstacle_source_!="boxes"; use_boxes_=obstacle_source_!="grid";
    private_.param("grid_unknown_is_obstacle",grid_unknown_is_obstacle_,false);
    private_.param("outside_grid_is_warning",outside_grid_is_warning_,false);
    private_.param("grid_occupied_threshold",grid_threshold_,50);
    private_.param("max_grid_cells",max_grid_cells_,500000);
    private_.param("max_grid_cell_checks",max_grid_cell_checks_,6000000);
    map_=frame(map_); robot_=frame(robot_); tracking_=frame(tracking_);
    auto d=[&](const char* name,double& value,double fallback) {
      private_.param(name,value,fallback);
      if (!std::isfinite(value) || value<=0) throw std::runtime_error(std::string("invalid ")+name);
    };
    d("planning_frequency",hz_,5); d("horizon",horizon_,15); d("path_spacing",spacing_,0.2);
    d("max_horizon",max_horizon_,std::max(horizon_,25.0));
    private_.param("rejoin_tail_distance",rejoin_tail_,1.0);
    private_.param("collision_start_distance",collision_start_distance_,5.0);
    d("lateral_spacing",offset_step_,0.75); d("corridor_half_width",corridor_,3);
    d("roll_in_distance",roll_in_,2); d("roll_in_speed_factor",roll_speed_,2);
    d("front_join_distance",front_join_distance_,1.0);
    d("front_join_search_distance",front_join_search_distance_,4.0);
    d("hold_distance",hold_,0.5); d("return_distance",return_,6);
    d("vehicle_length",length_,4); d("vehicle_width",width_,1.4); d("wheelbase",wheelbase_,2.9);
    d("side_margin",side_margin_,0.1);
    private_.param("rear_margin",rear_margin_,0.0);
    if (!std::isfinite(rear_margin_) || rear_margin_<0)
      throw std::runtime_error("invalid rear_margin");
    private_.param("front_margin",front_margin_,0.4);
    if (!std::isfinite(front_margin_) || front_margin_<0)
      throw std::runtime_error("invalid front_margin");
    d("max_steering_degrees",steering_,30); d("max_route_deviation",max_deviation_,3);
    private_.param("check_turning_radius",check_turning_radius_,false);
    private_.param("check_preview_corridor",check_preview_corridor_,false);
    private_.param("curvature_tolerance",curvature_tolerance_,0.20);
    d("max_global_path_deviation",max_global_deviation_,3);
    d("validation_tracking_error",validation_tracking_error_,2.0);
    d("obstacles_timeout",objects_timeout_,1);
    d("odom_timeout",odom_timeout_,1.0); d("tf_timeout",tf_timeout_,1);
    d("centre_weight",centre_weight_,1); d("transition_weight",transition_weight_,1.5);
    d("curvature_weight",curvature_weight_,10); d("clearance_weight",clearance_weight_,0.5);
    d("switch_cost_margin",switch_margin_,0.2);
    private_.param("candidate_count",count_,5); private_.param("max_obstacles",max_obstacles_,200);
    private_.param("max_path_points",max_points_,400);
    private_.param("reference_smoothing_iterations",smoothing_iterations_,30);
    if (map_.empty() || robot_.empty() || tracking_.empty() ||
        front_join_search_distance_<front_join_distance_ || front_join_search_distance_>max_horizon_ || count_<3 || count_>11 || count_%2==0 ||
        hz_>10 || spacing_<0.1 || max_horizon_>40 || max_horizon_<horizon_ ||
        max_horizon_/spacing_+2>max_points_ ||
        !std::isfinite(rejoin_tail_) || rejoin_tail_<0 || rejoin_tail_>5 ||
        !std::isfinite(collision_start_distance_) || collision_start_distance_<0 ||
        collision_start_distance_>max_horizon_ ||
        !std::isfinite(curvature_tolerance_) || curvature_tolerance_<0 || curvature_tolerance_>1 ||
        max_points_>500 || max_obstacles_<1 || max_obstacles_>500 ||
        smoothing_iterations_<0 || smoothing_iterations_>100 ||
        grid_threshold_<1 || grid_threshold_>100 || max_grid_cells_<1 || max_grid_cells_>1000000 ||
        max_grid_cell_checks_<1000 || max_grid_cell_checks_>20000000 ||
        wheelbase_>length_ || steering_>=60 || roll_in_+hold_+return_+rejoin_tail_>max_horizon_ ||
        (check_preview_corridor_ && corridor_<=width_/2+side_margin_))
      throw std::runtime_error("invalid/budget-exceeding rollout configuration");
    std::string route,objects,odom;
    private_.param<std::string>("route_topic",route,"/path_tracker/planning/global_path");
    private_.param<std::string>("obstacles_topic",objects,"/obstacle_detector/objects");
    private_.param<std::string>("odom_topic",odom,"/odom");
    route_sub_=nh_.subscribe(route,1,&Replanner::routeCallback,this);
    if (use_boxes_) objects_sub_=nh_.subscribe(objects,1,&Replanner::objectsCallback,this);
    odom_sub_=nh_.subscribe(odom,1,&Replanner::odomCallback,this);
    if (use_grid_) {
      std::string grid_topic,health_topic;
      private_.param<std::string>("obstacle_grid_topic",grid_topic,"/local_obstacles/grid");
      boundary_.configure(private_,map_,use_grid_);
      if (boundary_.enabled())
        grid_sub_=nh_.subscribe(boundary_.topic(),1,&Replanner::layersCallback,this);
      else
        grid_sub_=nh_.subscribe(grid_topic,1,&Replanner::gridCallback,this);
      private_.param<std::string>("obstacle_grid_valid_topic",health_topic,"/local_obstacles/valid");
      grid_health_sub_=nh_.subscribe(health_topic,1,&Replanner::gridHealthCallback,this);
    }
    path_pub_=private_.advertise<nav_msgs::Path>("selected_path",1,true);
    markers_pub_=private_.advertise<visualization_msgs::MarkerArray>("markers",1,true);
    valid_pub_=private_.advertise<std_msgs::Bool>("valid",1,true);
    ready_pub_=private_.advertise<std_msgs::Bool>("inputs_ready",1,true);
    status_pub_=private_.advertise<std_msgs::String>("status",1,true);
    validation_service_=private_.advertiseService("validate_path",&Replanner::validatePath,this);
    timer_=nh_.createTimer(ros::Duration(1/hz_),&Replanner::tick,this);
    ROS_INFO("Rollout replanner PREVIEW ONLY: %d candidates at %.1f Hz; no control outputs",count_,hz_);
  }
};
} // namespace preview
int main(int argc,char** argv) {
  ros::init(argc,argv,"rollout_replanner");
  try { preview::Replanner planner; ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL("Rollout preview configuration: %s",e.what()); return 1; }
  return 0;
}

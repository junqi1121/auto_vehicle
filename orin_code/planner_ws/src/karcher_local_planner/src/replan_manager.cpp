// Decision/hand-over outputs. The tracker explicitly opts in via path_source=1.
// This node itself publishes no speed, brake or actuator commands.
#include <ros/ros.h>
#include <karcher_local_planner/rollout_geometry.hpp>
#include <karcher_local_planner/spliced_route.hpp>
#include <karcher_local_planner/RouteState.h>
#include <karcher_local_planner/TrackerCommand.h>
#include <karcher_local_planner/replan_execution.hpp>
#include <cstdint>
#include <karcher_local_planner/ValidatePath.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <sstream>

namespace preview {
class ReplanManager {
  using Clock=std::chrono::steady_clock;
  enum State { ORIGINAL=0, WAITING=1, REPLAN=2 };
  ros::NodeHandle nh_, private_{"~"};
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_{tf_};
  ros::Subscriber global_sub_, candidate_sub_, mode_sub_, interaction_sub_, ready_sub_, source_sub_, force_sub_;
  ros::Subscriber temporary_stop_sub_;
  bool temporary_stop_=false;
  Clock::time_point force_received_{};
  ros::Time force_stamp_;
  bool force_active_=false, force_forward_allowed_=false, published_hold_=true;
  void forceCallback(const karcher_local_planner::TrackerCommand::ConstPtr& msg) {
    force_received_=Clock::now(); force_stamp_=msg->header.stamp;
    force_active_=msg->force_forward && msg->inputs_valid;
  }
  ros::Publisher chosen_pub_, committed_pub_, state_pub_, hold_pub_, request_pub_, status_pub_, active_pub_, plan_pub_, route_state_pub_;
  ros::ServiceClient validator_;
  ros::Timer timer_;
  Route global_, committed_, planned_;
  nav_msgs::Path committed_path_, planned_path_;
  std::uint64_t route_id_=0;
  double join_plan_s_=0, join_global_s_=0, splice_join_length_=2.0;
  struct PendingCandidate {
    nav_msgs::Path::ConstPtr path;
    Clock::time_point received;
    std::size_t generation;
  };
  CandidateInbox<PendingCandidate> pending_;
  ProgressWatch progress_watch_;
  Clock::time_point ready_received_{};
  ros::Time trigger_stamp_;
  State state_=ORIGINAL;
  int mode_=0, interaction_=2, autonomous_mode_, tracker_source_=0;
  bool have_tracker_source_=false;
  double rejoin_error_m_=-1, rejoin_error_degrees_=-1, rejoin_gate_remaining_m_=-1;
  bool have_mode_=false, have_interaction_=false, global_valid_=false;
  bool require_interaction_, monitor_in_manual_, have_global_progress_=false;
  bool armed_=false;
  bool inputs_ready_=false;
  bool early_rejoin_enabled_=true, original_handover_grace_=false;
  EarlyRejoinGate early_rejoin_gate_;
  std::string early_rejoin_status_="no committed rejoin context";
  double early_rejoin_min_progress_=1.0;
  std::size_t candidate_generation_=0, trigger_generation_=0;
  double global_progress_=0, committed_progress_=0;
  std::uint64_t plan_sequence_=0, active_plan_id_=0, request_sequence_=0;
  std::size_t accepted_generation_=0, ignored_previews_=0, dropped_pending_=0;
  bool execution_hold_active_=false;
  std::string hold_reason_, last_replan_reason_, last_candidate_rejection_;
  std::string map_, robot_, last_reason_="startup";
  double hz_, timeout_, minimum_progress_, candidate_timeout_, tf_timeout_;
  double validation_timeout_, tracking_error_, completion_, rejoin_distance_, rejoin_heading_;
  double replan_start_grace_;
  double goal_distance_, preview_distance_, preview_spacing_, max_global_deviation_, max_replan_path_length_;

  bool fresh(Clock::time_point received,ros::Time stamp,double timeout) const {
    if (received==Clock::time_point{} || stamp.isZero() ||
        std::chrono::duration<double>(Clock::now()-received).count()>timeout) return false;
    const double age=(ros::Time::now()-stamp).toSec();
    return age>=-0.2 && age<=timeout;
  }
  Route geometry(const nav_msgs::Path& path,bool orientations=false) const {
    if (frame(path.header.frame_id)!=map_ || path.poses.size()<2 || path.poses.size()>50000)
      throw std::runtime_error("invalid path frame/count");
    Route result;
    for (const auto& pose:path.poses) {
      if (!pose.header.frame_id.empty() && frame(pose.header.frame_id)!=map_)
        throw std::runtime_error("mixed path frames");
      Point p{pose.pose.position.x,pose.pose.position.y};
      if (!finite(p) || !std::isfinite(pose.pose.position.z))
        throw std::runtime_error("nonfinite path point");
      if (orientations) yaw(pose.pose.orientation);
      if (result.p.empty() || norm(p-result.p.back())>0.001) result.p.push_back(p);
    }
    if (result.p.size()<2) throw std::runtime_error("path has no length");
    result.measure(); return result;
  }
  nav_msgs::Path emptyPath() const {
    nav_msgs::Path result;
    result.header.frame_id=map_; result.header.stamp=ros::Time::now(); return result;
  }
  static double nowSeconds() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  }
  void resetProgress() { progress_watch_.reset(nowSeconds()); }
  void holdForUnavailableInput(const std::string& reason) {
    progress_watch_.pause();
    publish(emptyPath(),true,reason);
  }
  void clearCommit(bool clear_rejoin_context=true) {
    committed_=Route{}; committed_path_=emptyPath(); committed_progress_=0;
    active_plan_id_=0; accepted_generation_=0; execution_hold_active_=false;
    if (clear_rejoin_context) {
      early_rejoin_gate_=EarlyRejoinGate{}; join_plan_s_=join_global_s_=0;
    }
    committed_pub_.publish(committed_path_);
  }
  nav_msgs::Path pathMessage(const Route& route) const {
    auto output=emptyPath();
    for (std::size_t i=0;i<route.p.size();++i) {
      geometry_msgs::PoseStamped p; p.header=output.header;
      p.pose.position.x=route.p[i].x; p.pose.position.y=route.p[i].y;
      tf2::Quaternion q; q.setRPY(0,0,route.at(route.s[i]).heading);
      p.pose.orientation=tf2::toMsg(q); output.poses.push_back(p);
    }
    return output;
  }
  void installRoute(const Route& route) {
    auto message=pathMessage(route);
    // This stamp identifies static geometry; only RouteState is a heartbeat.
    if (message.header.stamp<=planned_path_.header.stamp)
      message.header.stamp=planned_path_.header.stamp+ros::Duration(0,1);
    for (auto& pose:message.poses) pose.header=message.header;
    planned_=route; planned_path_=std::move(message); ++route_id_;
    plan_pub_.publish(planned_path_);
  }
  void globalCallback(const nav_msgs::Path::ConstPtr& msg) {
    global_valid_=false;
    try {
      Route route=geometry(*msg);
      bool changed=route.p.size()!=global_.p.size();
      if (!changed) for (std::size_t i=0;i<route.p.size();++i)
        if (norm(route.p[i]-global_.p[i])>0.001) { changed=true; break; }
      global_=std::move(route); global_valid_=true;
      if (changed) {
        state_=ORIGINAL; resetProgress(); clearCommit(); have_global_progress_=false;
        original_handover_grace_=false; pending_.clear();
        last_reason_="global route changed; manager reset";
        installRoute(global_);
      }
    } catch (const std::exception& e) { global_valid_=false; last_reason_=e.what(); }
  }
  void candidateCallback(const nav_msgs::Path::ConstPtr& msg) {
    ++candidate_generation_;
    // Preview updates have no ownership of an executing (or held) commitment.
    if (state_!=WAITING) { ++ignored_previews_; return; }
    while (!pending_.empty() &&
           !fresh(pending_.front().received,pending_.front().path->header.stamp,candidate_timeout_))
      pending_.pop();
    const auto received=Clock::now();
    if (candidate_generation_<=trigger_generation_ || msg->header.stamp<=trigger_stamp_ ||
        msg->poses.size()<2 || msg->poses.size()>500 || frame(msg->header.frame_id)!=map_ ||
        !fresh(received,msg->header.stamp,candidate_timeout_)) return;
    if (!pending_.push({msg,received,candidate_generation_})) ++dropped_pending_;
  }
  void modeCallback(const std_msgs::Int32::ConstPtr& msg) { mode_=msg->data; have_mode_=true; }
  void interactionCallback(const std_msgs::Int32::ConstPtr& msg) {
    interaction_=msg->data; have_interaction_=true;
  }
  void sourceCallback(const std_msgs::Int32::ConstPtr& msg) {
    tracker_source_=msg->data; have_tracker_source_=true;
    if (tracker_source_!=1 && state_!=ORIGINAL && global_valid_) {
      state_=ORIGINAL; resetProgress(); clearCommit(); pending_.clear();
      original_handover_grace_=false; installRoute(global_);
      last_reason_="direct global tracking selected; managed bypass cleared";
    }
  }
  void readyCallback(const std_msgs::Bool::ConstPtr& msg) {
    ready_received_=Clock::now(); inputs_ready_=msg->data;
  }
  std::string paused() const {
    if (!monitor_in_manual_ && (!have_mode_ || mode_!=autonomous_mode_)) return "not in autonomous mode";
    if (require_interaction_ && !have_interaction_) return "waiting for interaction state";
    if (have_interaction_ && (interaction_<0 || interaction_>2 || interaction_==2))
      return "interaction stop/invalid state";
    return {};
  }
  Pose robot() {
    const auto t=tf_.lookupTransform(map_,robot_,ros::Time(0));
    if (!t.header.stamp.isZero()) {
      const double age=(ros::Time::now()-t.header.stamp).toSec();
      if (age>tf_timeout_ || age < -0.2) throw std::runtime_error("stale localization TF");
    }
    Pose p{{t.transform.translation.x,t.transform.translation.y},yaw(t.transform.rotation)};
    if (!finite(p.p)) throw std::runtime_error("nonfinite localization");
    return p;
  }
  bool stalled(double progress,bool startup_grace=false) {
    return progress_watch_.stalled(progress,nowSeconds(),startup_grace);
  }
  void requestReplan(const std::string& reason) {
    state_=WAITING; trigger_stamp_=ros::Time::now(); resetProgress(); clearCommit(false);
    pending_.clear(); original_handover_grace_=false;
    trigger_generation_=candidate_generation_; ++request_sequence_;
    last_replan_reason_=reason; last_reason_=reason; last_candidate_rejection_.clear();
  }
  bool validate(const nav_msgs::Path& path,std::string& reason,bool* healthy_inputs=nullptr,bool* obstacle=nullptr) {
    if (healthy_inputs) *healthy_inputs=false;
    if (obstacle) *obstacle=false;
    karcher_local_planner::ValidatePath request; request.request.path=path;
    const auto started=Clock::now();
    if (!validator_.call(request)) { reason="rollout validation service unavailable"; return false; }
    const double duration=std::chrono::duration<double>(Clock::now()-started).count();
    const double age=(ros::Time::now()-request.response.checked_at).toSec();
    if (request.response.checked_at.isZero() || duration>validation_timeout_ ||
        age < -0.2 || age>validation_timeout_) {
      reason="validation response stale/late"; return false;
    }
    reason=request.response.reason;
    if (healthy_inputs)
      *healthy_inputs=request.response.valid || request.response.inputs_valid || geometricValidationFailure(reason);
    if (obstacle) *obstacle=request.response.obstacle && request.response.inputs_valid;
    return request.response.valid;
  }
  bool withinGlobalLimit(const Route& path) const {
    if (path.s.back()>max_replan_path_length_) return false;
    const double span=max_replan_path_length_+max_global_deviation_;
    const double lo=std::max(0.0,global_progress_-span), hi=global_progress_+span;
    const int segments=std::max(1,static_cast<int>(std::ceil(path.s.back()/preview_spacing_)));
    const double step=path.s.back()/segments;
    for (int i=0; i<=segments; ++i) {
      const auto p=global_.project(path.at(step*i).p,lo,hi);
      if (p.distance+(i?step:0)>max_global_deviation_+1e-8) return false;
    }
    return true;
  }
  nav_msgs::Path window(const Route& route,double progress) const {
    return pathMessage(routeSlice(route,progress,
        std::min(route.s.back(),progress+preview_distance_),preview_spacing_));
  }
  bool originalForwardClear(const Pose&,const Projection& global,std::string& reason) {
    try {
      auto checked=window(global_,global.s);
      if (checked.poses.size()<2) throw std::runtime_error("global destination reached");
      if (!withinGlobalLimit(geometry(checked,true)))
        throw std::runtime_error("global forward route exceeds bounds");
      return validate(checked,reason);
    } catch (const std::exception& e) { reason=e.what(); return false; }
  }
  void resumeOriginal(const Projection& global,const std::string& reason) {
    state_=ORIGINAL; resetProgress(); clearCommit(); original_handover_grace_=true;
    pending_.clear(); last_reason_=reason; early_rejoin_status_="completed";
    stalled(global.s); installRoute(global_);
    publish(window(global_,global.s),false,last_reason_);
  }
  bool tryEarlyRejoin(const Pose& pose,const Projection& global) {
    if (!early_rejoin_enabled_) { early_rejoin_status_="disabled"; return false; }
    if (!early_rejoin_gate_.valid) { early_rejoin_status_="no committed rejoin context"; return false; }
    if (state_==REPLAN) {
      const auto current=planned_.project(pose.p,std::max(0.0,committed_progress_-1),
                                          committed_progress_+10,pose.heading,true);
      if (std::isfinite(current.distance)) committed_progress_=std::max(committed_progress_,current.s);
      if (committed_progress_+completion_<join_plan_s_) {
        early_rejoin_status_="waiting to reach frozen global splice"; return false;
      }
    }
    if (global.s+1e-8<early_rejoin_gate_.global_s) {
      early_rejoin_status_="waiting to reach global continuation"; return false;
    }
    if (!earlyRejoinAligned(early_rejoin_gate_,global,pose,rejoin_distance_,rejoin_heading_)) {
      early_rejoin_status_="waiting for global position/heading alignment"; return false;
    }
    std::string reason;
    if (!originalForwardClear(pose,global,reason)) {
      early_rejoin_status_="original forward route not valid: "+reason; return false;
    }
    resumeOriginal(global,"early global rejoin; original forward route validated");
    return true;
  }
  bool replanningActive() const {
    // A continuously running shadow rollout is not vehicle replanning activity.
    return have_tracker_source_ && tracker_source_==1 && have_mode_ &&
        mode_==autonomous_mode_ && (state_==WAITING || state_==REPLAN);
  }
  void publish(const nav_msgs::Path& chosen,bool hold,const std::string& reason,bool obstacle_hold=false) {
    published_hold_=hold;
    force_forward_allowed_=(!hold || obstacle_hold) && inputs_ready_;
    execution_hold_active_=state_==REPLAN && hold;
    hold_reason_=hold ? reason : std::string{};
    const bool replan_active=replanningActive();
    std_msgs::Bool active; active.data=replan_active; active_pub_.publish(active);
    karcher_local_planner::RouteState decision;
    decision.header.stamp=ros::Time::now(); decision.header.frame_id=map_;
    decision.route_stamp=planned_path_.header.stamp; decision.route_id=route_id_;
    decision.state=state_; decision.hold=hold || planned_.p.size()<2;
    decision.force_forward_allowed=force_forward_allowed_;
    decision.progress=state_==REPLAN ? committed_progress_ : global_progress_;
    decision.global_progress=global_progress_;
    route_state_pub_.publish(decision);
    chosen_pub_.publish(chosen);
    std_msgs::Int32 state; state.data=state_; state_pub_.publish(state);
    std_msgs::Bool flag; flag.data=hold; hold_pub_.publish(flag);
    flag.data=state_==WAITING && armed_; request_pub_.publish(flag);
    std::ostringstream text;
    text<<"DECISION OUTPUT; execution selected in tracker path_source; armed="<<armed_<<"; state="<<state_<<"; "<<reason
        <<"; last_transition="<<last_reason_<<"; mode="<<mode_<<"; interaction="<<interaction_
        <<"; no_progress_timeout="<<timeout_<<"; minimum_progress="<<minimum_progress_;
    text<<"; replan_start_grace="<<replan_start_grace_;
    text<<"; early_rejoin="<<early_rejoin_status_<<"; early_rejoin_gate_valid="<<early_rejoin_gate_.valid
        <<"; early_rejoin_global_s="<<early_rejoin_gate_.global_s
        <<"; original_handover_grace="<<original_handover_grace_;
    text<<"; replan_active="<<replan_active<<"; tracker_path_source="<<tracker_source_
        <<"; rejoin_distance_error_m="<<rejoin_error_m_
        <<"; rejoin_heading_error_degrees="<<rejoin_error_degrees_
        <<"; rejoin_gate_remaining_m="<<rejoin_gate_remaining_m_
        <<"; rejoin_distance_limit_m="<<rejoin_distance_
        <<"; rejoin_heading_limit_degrees="<<rejoin_heading_*180/PI;
    text<<"; path_plan_id="<<route_id_<<"; path_plan_points="<<planned_.p.size()
        <<"; splice_route_s="<<join_plan_s_<<"; splice_global_s="<<join_global_s_;
    text<<"; committed_plan_id="<<active_plan_id_<<"; last_plan_id="<<plan_sequence_
        <<"; accepted_candidate_generation="<<accepted_generation_
        <<"; replan_request_id="<<request_sequence_<<"; replan_reason="<<last_replan_reason_
        <<"; hold_reason="<<hold_reason_<<"; committed_hold="<<execution_hold_active_
        <<"; progress_paused="<<progress_watch_.paused()
        <<"; pending_candidates="<<pending_.size()<<"; ignored_preview_updates="<<ignored_previews_
        <<"; dropped_pending_candidates="<<dropped_pending_<<"; last_candidate_rejection="<<last_candidate_rejection_;
    if (progress_watch_.anchored()) text<<"; seconds_since_progress="
      <<progress_watch_.noProgressSeconds(nowSeconds());
    std_msgs::String status; status.data=text.str(); status_pub_.publish(status);
  }
  void tick(const ros::TimerEvent&) {
    armed_=false;
    rejoin_error_m_=rejoin_error_degrees_=rejoin_gate_remaining_m_=-1;
    try {
      if (!global_valid_) throw std::runtime_error("waiting for valid global route");
      const auto pause=paused();
      if (!pause.empty()) {
        have_global_progress_=false; holdForUnavailableInput(pause); return;
      }
      if (!inputs_ready_ || ready_received_==Clock::time_point{} ||
          std::chrono::duration<double>(Clock::now()-ready_received_).count()>candidate_timeout_)
        throw std::runtime_error("waiting for fresh rollout input readiness");
      const auto pose=robot();
      const auto global=global_.project(pose.p,have_global_progress_?std::max(0.0,global_progress_-5):0,
                                        have_global_progress_?global_progress_+30:global_.s.back(),pose.heading,true);
      if (!std::isfinite(global.distance) || global.distance>max_global_deviation_)
        throw std::runtime_error("off global route / wrong heading");
      global_progress_=global.s; have_global_progress_=true;
      rejoin_error_m_=global.distance;
      rejoin_error_degrees_=std::abs(wrap(pose.heading-global.heading))*180/PI;
      if (early_rejoin_gate_.valid)
        rejoin_gate_remaining_m_=std::max(0.0,early_rejoin_gate_.global_s-global.s);
      if (global_.s.back()-global.s<=goal_distance_ && norm(pose.p-global_.p.back())<=goal_distance_) {
        const bool restore_global=state_!=ORIGINAL;
        state_=ORIGINAL; resetProgress(); pending_.clear();
        if (!committed_.p.empty() || early_rejoin_gate_.valid) clearCommit();
        if (restore_global) installRoute(global_);
        original_handover_grace_=false; early_rejoin_status_="global destination reached";
        publish(emptyPath(),true,"global destination reached"); return;
      }
      if (!have_tracker_source_ || tracker_source_!=1) {
        resetProgress();
        publish(window(global_,global.s),false,"direct global tracking; manager execution not selected"); return;
      }
      if (temporary_stop_) {
        // An intentional operator stop must not become a no-progress replan.
        // Keep the selected route/commitment and its existing hold decision.
        resetProgress(); pending_.clear();
        publish(published_hold_ ? emptyPath() : window(planned_,state_==REPLAN ? committed_progress_ : global.s),
                published_hold_,"joystick B temporary stop; manager commitment retained",force_forward_allowed_);
        return;
      }
      armed_=true;
      if (force_active_ && fresh(force_received_,force_stamp_,0.3)) {
        // Retain ownership/geometry and suspend stall timing/preview acceptance.
        // Advance spatial progress, otherwise a long override outruns the
        // bounded projection window when A is released.
        resetProgress(); pending_.clear();
        if (state_==REPLAN) {
          const auto current=planned_.project(pose.p,std::max(0.0,committed_progress_-1),
                                               committed_progress_+10,pose.heading,true);
          if (!std::isfinite(current.distance) || current.distance>tracking_error_) {
            holdForUnavailableInput("hold-A blocked: invalid committed-path tracking"); return;
          }
          committed_progress_=std::max(committed_progress_,current.s);
          if (planned_.s.back()-committed_progress_<=completion_) {
            publish(emptyPath(),true,"hold-A blocked: committed route endpoint"); return;
          }
          const auto checked=window(planned_,std::max(0.0,committed_progress_-0.15));
          if (!withinGlobalLimit(geometry(checked,true))) {
            holdForUnavailableInput("hold-A blocked: committed route exceeds global limit"); return;
          }
          std::string reason;
          bool healthy_inputs=false, obstacle=false;
          const bool valid=validate(checked,reason,&healthy_inputs,&obstacle);
          if (!healthy_inputs || (!valid && !obstacle)) {
            holdForUnavailableInput("hold-A blocked: "+reason); return;
          }
          publish(valid ? window(planned_,committed_progress_) : emptyPath(),!valid,
                  "hold-A follows frozen /path_plan; commitment retained",obstacle);
          return;
        }
        publish(published_hold_ ? emptyPath() : window(planned_,state_==REPLAN ? committed_progress_ : global.s),
                published_hold_,"hold-A override active; manager commitment retained",force_forward_allowed_);
        return;
      }
      if (state_==ORIGINAL) {
        const bool no_progress=stalled(global.s,original_handover_grace_);
        if (original_handover_grace_ && progress_watch_.sinceReset(nowSeconds())>=timeout_+replan_start_grace_)
          original_handover_grace_=false;
        if (no_progress) requestReplan("no progress on global route");
        else { publish(window(global_,global.s),false,"original global route selected"); return; }
      }
      if (tryEarlyRejoin(pose,global)) return;
      if (state_==REPLAN) {
        const auto current=planned_.project(pose.p,std::max(0.0,committed_progress_-1),
                                               committed_progress_+10,pose.heading,true);
        if (!std::isfinite(current.distance)) {
          holdForUnavailableInput("committed plan retained: progress projection unavailable / wrong heading"); return;
        }
        committed_progress_=std::max(committed_progress_,current.s);
        const bool tracking_ok=current.distance<=tracking_error_;
        const bool at_end=planned_.s.back()-current.s<=completion_ &&
                          norm(pose.p-planned_.p.back())<=completion_;
        if (at_end && global.distance<=rejoin_distance_ &&
            std::abs(wrap(pose.heading-global.heading))<=rejoin_heading_) {
          std::string reason;
          if (originalForwardClear(pose,global,reason)) {
            resumeOriginal(global,"replan completed; original forward route validated"); return;
          }
          early_rejoin_status_="endpoint original-route validation failed: "+reason;
        }
        const auto checked=window(planned_,std::max(0.0,current.s-0.15));
        const bool in_bounds=withinGlobalLimit(geometry(checked,true));
        std::string validation_reason;
        bool healthy_inputs=false, obstacle=false;
        const bool path_valid=validate(checked,validation_reason,&healthy_inputs,&obstacle);
        std::string hold_reason;
        if (!healthy_inputs) hold_reason="validation inputs unavailable: "+validation_reason;
        else if (!tracking_ok) hold_reason="vehicle left committed path / wrong heading";
        else if (!in_bounds) hold_reason="committed path exceeds original global-path limit";
        else if (!path_valid) hold_reason="committed path invalid: "+validation_reason;
        else if (at_end) hold_reason="committed endpoint awaiting a clear global rejoin";
        const bool safe=hold_reason.empty();
        bool no_progress=false;
        if (healthy_inputs) {
          // Clearing a temporary hold resumes the SAME plan and allows existing
          // brake-release/startup grace before measuring a new stall.
          if (safe && execution_hold_active_) resetProgress();
          no_progress=stalled(committed_progress_,true);
        } else progress_watch_.pause();
        const auto decision=committedDecision(healthy_inputs,safe,no_progress);
        if (decision==CommittedDecision::REQUEST_REPLAN) {
          requestReplan("no progress on committed path"+
                        (hold_reason.empty()?std::string{}:std::string("; last hold: ")+hold_reason));
          publish(emptyPath(),true,"waiting for first feasible path after committed-path stall",true); return;
        }
        if (decision==CommittedDecision::HOLD) {
          publish(emptyPath(),true,"committed plan retained; "+hold_reason,
                  healthy_inputs && tracking_ok && in_bounds && !at_end && obstacle); return;
        }
        publish(window(planned_,committed_progress_),false,"following frozen spliced route"); return;
      }
      // Process fresh post-trigger candidates in arrival order. Rejections do
      // not replace an accepted plan. Limit synchronous validation work per tick.
      int validation_attempts=0;
      while (!pending_.empty() && validation_attempts<2) {
        const auto pending=pending_.pop();
        const auto& path=*pending.path;
        if (pending.generation<=trigger_generation_ || path.header.stamp<=trigger_stamp_ ||
            !fresh(pending.received,path.header.stamp,candidate_timeout_)) {
          last_candidate_rejection_="pending candidate expired/pre-trigger"; continue;
        }
        Route candidate;
        try { candidate=geometry(path,true); }
        catch (const std::exception& e) { last_candidate_rejection_=e.what(); continue; }
        if (candidate.s.back()<=2*completion_ || !withinGlobalLimit(candidate)) {
          last_candidate_rejection_="candidate too short or outside global-path bounds"; continue;
        }
        std::string reason; ++validation_attempts;
        if (!validate(path,reason)) { last_candidate_rejection_=reason; continue; }
        if (!fresh(pending.received,path.header.stamp,candidate_timeout_)) {
          last_candidate_rejection_="candidate expired during validation"; continue;
        }
        const auto accepted_pose=robot();
        const auto accepted_global=global_.project(accepted_pose.p,std::max(0.0,global_progress_-5),
                                                   global_progress_+30,accepted_pose.heading,true);
        const auto p=candidate.project(accepted_pose.p,0,candidate.s.back(),accepted_pose.heading,true);
        if (!std::isfinite(accepted_global.distance) || accepted_global.distance>max_global_deviation_ ||
            !std::isfinite(p.distance) || p.distance>tracking_error_) {
          last_candidate_rejection_="validated candidate no longer matches current vehicle pose"; continue;
        }
        const auto first=candidate.at(0);
        const auto start=global_.project(first.p,std::max(0.0,accepted_global.s-max_replan_path_length_),
                                        accepted_global.s+max_replan_path_length_,first.heading,true);
        SplicedRoute spliced;
        try {
          if (!std::isfinite(start.distance)) throw std::runtime_error("candidate start cannot match global route");
          spliced=spliceRoute(candidate,global_,start.s,early_rejoin_min_progress_,rejoin_distance_,
              rejoin_heading_,splice_join_length_,preview_spacing_,max_replan_path_length_,max_global_deviation_);
        } catch (const std::exception& e) { last_candidate_rejection_=e.what(); continue; }
        // Validate the entire bypass/connector and a forward part of the global
        // continuation. The unobserved distant global remainder is a reference.
        const auto checked_route=routeSlice(spliced.full,0,
            std::min(spliced.full.s.back(),spliced.join_s+std::min(5.0,preview_distance_)),preview_spacing_);
        if (!withinGlobalLimit(checked_route) || !validate(pathMessage(checked_route),reason)) {
          last_candidate_rejection_=reason.empty()?"splice exceeds global-path bounds":reason; continue;
        }
        const auto final_pose=robot();
        const auto progress=spliced.full.project(final_pose.p,0,
            std::min(10.0,spliced.full.s.back()),final_pose.heading,true);
        if (!std::isfinite(progress.distance) || progress.distance>tracking_error_) {
          last_candidate_rejection_="splice no longer matches vehicle pose"; continue;
        }
        if (!fresh(pending.received,path.header.stamp,candidate_timeout_)) {
          last_candidate_rejection_="candidate expired during acceptance checks"; continue;
        }
        // Publish ownership only after every acceptance check has completed.
        committed_=spliced.detour; committed_path_=pathMessage(committed_);
        join_plan_s_=spliced.join_s; join_global_s_=spliced.global_join_s;
        active_plan_id_=++plan_sequence_; accepted_generation_=pending.generation;
        global_progress_=accepted_global.s;
        early_rejoin_gate_.valid=true; early_rejoin_gate_.global_s=join_global_s_;
        early_rejoin_status_="waiting to reach frozen global splice";
        original_handover_grace_=false; pending_.clear(); last_candidate_rejection_.clear();
        committed_progress_=progress.s; state_=REPLAN; resetProgress(); stalled(progress.s,true);
        installRoute(spliced.full);
        last_reason_="accepted first feasible post-trigger path; commitment frozen";
        committed_pub_.publish(committed_path_);
        publish(window(planned_,committed_progress_),false,last_reason_); return;
      }
      publish(emptyPath(),true,last_candidate_rejection_.empty() ?
          "waiting for first fresh feasible post-trigger path" : "waiting: "+last_candidate_rejection_,true);
    } catch (const std::exception& e) {
      armed_=false; holdForUnavailableInput(e.what());
      ROS_WARN_THROTTLE(2,"Replan manager: %s",e.what());
    }
  }

public:
  ReplanManager() {
    private_.param<std::string>("map_frame",map_,"map"); private_.param<std::string>("robot_frame",robot_,"front_link");
    map_=frame(map_); robot_=frame(robot_);
    auto d=[&](const char* name,double& value,double fallback) {
      private_.param(name,value,fallback);
      if (!std::isfinite(value) || value<=0) throw std::runtime_error(std::string("invalid ")+name);
    };
    d("frequency",hz_,5); d("no_progress_timeout",timeout_,5); d("minimum_progress",minimum_progress_,0.2);
    private_.param("replan_start_grace",replan_start_grace_,2.0);
    if (!std::isfinite(replan_start_grace_) || replan_start_grace_<0)
      throw std::runtime_error("invalid replan_start_grace");
    d("candidate_timeout",candidate_timeout_,1.0);
    d("tf_timeout",tf_timeout_,1.0); d("validation_timeout",validation_timeout_,1.0);
    d("tracking_error",tracking_error_,2.0); d("completion_distance",completion_,0.5);
    d("rejoin_distance",rejoin_distance_,0.5); d("rejoin_heading_degrees",rejoin_heading_,45);
    private_.param("early_rejoin_enabled",early_rejoin_enabled_,true);
    d("early_rejoin_min_progress",early_rejoin_min_progress_,1.0);
    rejoin_heading_*=PI/180;
    d("goal_distance",goal_distance_,0.5); d("preview_distance",preview_distance_,15);
    d("max_replan_path_length",max_replan_path_length_,std::max(50.0,2*preview_distance_));
    d("splice_join_length",splice_join_length_,2.0);
    d("preview_spacing",preview_spacing_,0.2); d("max_global_path_deviation",max_global_deviation_,3);
    private_.param("autonomous_mode",autonomous_mode_,3);
    private_.param("require_interaction_state",require_interaction_,true);
    private_.param("monitor_in_manual",monitor_in_manual_,false);
    if (map_.empty() || robot_.empty() || hz_>10 || preview_spacing_<0.1 || preview_distance_>40 ||
        max_replan_path_length_<preview_distance_ || max_replan_path_length_>100 ||
        early_rejoin_min_progress_>max_replan_path_length_ ||
        max_replan_path_length_/preview_spacing_>1000 ||
        preview_distance_/preview_spacing_>500 || rejoin_heading_>=PI/2)
      throw std::runtime_error("invalid/budget-exceeding manager configuration");
    progress_watch_.configure(timeout_,minimum_progress_,replan_start_grace_);
    resetProgress();
    auto topic=[&](const char* name,const char* fallback) {
      std::string value; private_.param<std::string>(name,value,fallback); return value;
    };
    global_sub_=nh_.subscribe(topic("global_path_topic","/path_tracker/planning/global_path"),1,&ReplanManager::globalCallback,this);
    candidate_sub_=nh_.subscribe(topic("rollout_topic","/rollout_replanner/selected_path"),10,&ReplanManager::candidateCallback,this);
    mode_sub_=nh_.subscribe(topic("mode_topic","/mode_state"),1,&ReplanManager::modeCallback,this);
    source_sub_=nh_.subscribe(topic("tracker_path_source_topic","/path_tracker/path_source"),1,&ReplanManager::sourceCallback,this);
    interaction_sub_=nh_.subscribe(topic("interaction_topic","/interaction/state"),1,&ReplanManager::interactionCallback,this);
    ready_sub_=nh_.subscribe(topic("inputs_ready_topic","/rollout_replanner/inputs_ready"),1,&ReplanManager::readyCallback,this);
    validator_=nh_.serviceClient<karcher_local_planner::ValidatePath>(topic("validation_service","/rollout_replanner/validate_path"));
    plan_pub_=nh_.advertise<nav_msgs::Path>(topic("path_plan_topic","/path_plan"),1,true);
    route_state_pub_=private_.advertise<karcher_local_planner::RouteState>("route_state",1,true);
    force_sub_=nh_.subscribe("/path_tracker/drive_command",1,&ReplanManager::forceCallback,this);
    temporary_stop_sub_=nh_.subscribe<std_msgs::Bool>("/temporary_stop/active",1,
      [this](const std_msgs::Bool::ConstPtr& msg) { temporary_stop_=msg->data; });
    chosen_pub_=private_.advertise<nav_msgs::Path>("chosen_path",1,true);
    committed_pub_=private_.advertise<nav_msgs::Path>("committed_path",1,true);
    state_pub_=private_.advertise<std_msgs::Int32>("state",1,true);
    hold_pub_=private_.advertise<std_msgs::Bool>("hold_requested",1,true);
    request_pub_=private_.advertise<std_msgs::Bool>("replan_requested",1,true);
    status_pub_=private_.advertise<std_msgs::String>("status",1,true);
    active_pub_=private_.advertise<std_msgs::Bool>("replan_active",1,true);
    publish(emptyPath(),true,"startup; waiting for inputs");
    timer_=nh_.createTimer(ros::Duration(1/hz_),&ReplanManager::tick,this);
    ROS_INFO("Replan manager: %.2f m progress / %.1f s; tracker path_source selects execution",minimum_progress_,timeout_);
  }
};
} // namespace preview
int main(int argc,char** argv) {
  ros::init(argc,argv,"replan_manager");
  try { preview::ReplanManager manager; ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL("Replan manager startup: %s",e.what()); return 1; }
  return 0;
}

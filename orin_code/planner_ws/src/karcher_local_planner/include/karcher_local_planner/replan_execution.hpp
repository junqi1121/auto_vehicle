#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>

namespace preview {
// Oldest pending arrival stays first. Capacity pressure never replaces it.
template<class T> class CandidateInbox {
  std::deque<T> entries_;
  std::size_t capacity_;
public:
  explicit CandidateInbox(std::size_t capacity=8):capacity_(capacity) {}
  bool push(T value) {
    if (entries_.size()>=capacity_) return false;
    entries_.push_back(std::move(value)); return true;
  }
  bool empty() const { return entries_.empty(); }
  std::size_t size() const { return entries_.size(); }
  const T& front() const { return entries_.front(); }
  T pop() { T value=std::move(entries_.front()); entries_.pop_front(); return value; }
  void clear() { entries_.clear(); }
};

// Monotonic seconds are passed explicitly, allowing offline state-policy checks.
// Invalid-data/mode pauses never accumulate evidence of a vehicle stall.
class ProgressWatch {
  double timeout_=2, minimum_=0.2, grace_=2;
  double anchor_=0, last_progress_=0, last_sample_=0, reset_at_=0;
  bool anchored_=false, paused_=false;
public:
  void configure(double timeout,double minimum,double grace) {
    if (!std::isfinite(timeout) || timeout<=0 || !std::isfinite(minimum) || minimum<=0 ||
        !std::isfinite(grace) || grace<0) throw std::runtime_error("invalid progress timing");
    timeout_=timeout; minimum_=minimum; grace_=grace;
  }
  void reset(double now) {
    anchored_=false; paused_=false; last_progress_=last_sample_=reset_at_=now;
  }
  void pause() { paused_=true; }
  bool stalled(double progress,double now,bool startup_grace) {
    if (!std::isfinite(progress) || !std::isfinite(now))
      throw std::runtime_error("invalid progress sample");
    if (paused_) reset(now);
    if (!anchored_ || progress>=anchor_+minimum_) {
      anchor_=progress; last_progress_=now; anchored_=true;
    }
    last_sample_=now;
    return now-last_progress_>=timeout_ &&
        (!startup_grace || now-reset_at_>=timeout_+grace_);
  }
  bool anchored() const { return anchored_; }
  bool paused() const { return paused_; }
  double sinceReset(double now) const { return std::max(0.0,now-reset_at_); }
  double noProgressSeconds(double now) const {
    return anchored_ ? std::max(0.0,(paused_?last_sample_:now)-last_progress_) : 0.0;
  }
};

enum class CommittedDecision { FOLLOW, HOLD, REQUEST_REPLAN };
inline CommittedDecision committedDecision(bool healthy_inputs,bool path_safe,bool stalled) {
  if (!healthy_inputs) return CommittedDecision::HOLD;
  if (stalled) return CommittedDecision::REQUEST_REPLAN;
  return path_safe ? CommittedDecision::FOLLOW : CommittedDecision::HOLD;
}

// Existing validation replies have no typed fault code. Only known geometry /
// tracking rejections can count toward a stall; unknown or sensor/TF/RPC errors
// conservatively pause timing while preserving the commitment.
inline bool geometricValidationFailure(std::string reason) {
  const std::string current="current footprint: ";
  if (reason.compare(0,current.size(),current)==0) reason.erase(0,current.size());
  for (const char* prefix:{"grid collision:","collision:","outside preview corridor",
      "outside obstacle grid","global path deviation:","turning radius:",
      "vehicle too far from retained path / wrong heading",
      "cannot associate current pose to route","cannot associate retained path to route",
      "retained path exceeds length budget","invalid retained path frame/count",
      "mixed retained path frames","invalid/duplicate retained path point"})
    if (reason.compare(0,std::string(prefix).size(),prefix)==0) return true;
  return false;
}
} // namespace preview

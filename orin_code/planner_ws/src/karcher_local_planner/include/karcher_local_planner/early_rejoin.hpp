#pragma once
#include <karcher_local_planner/rollout_geometry.hpp>

namespace preview {
struct EarlyRejoinGate {
  bool valid=false;
  double global_s=0, peak_offset=0;
};

// Freeze the end of the departure/maximum-offset section at commitment time.
// Matching uses a bounded, forward-heading-compatible part of the global route.
inline EarlyRejoinGate earlyRejoinGate(const Route& path, const Route& global,
    double start_global_s, double minimum_progress, double rejoin_distance,
    double max_path_length, double global_margin) {
  EarlyRejoinGate gate;
  if (path.p.size()<2 || global.p.size()<2) return gate;
  std::vector<Projection> matched;
  const double lo=std::max(0.0,start_global_s-global_margin);
  const double hi=start_global_s+max_path_length+global_margin;
  double previous=start_global_s;
  for (std::size_t i=0; i<path.p.size(); ++i) {
    const auto pose=path.at(path.s[i]);
    const auto p=global.project(pose.p,lo,hi,pose.heading,true);
    if (!std::isfinite(p.distance) || p.s+0.5<previous) return gate;
    previous=std::max(previous,p.s);
    gate.peak_offset=std::max(gate.peak_offset,p.distance);
    matched.push_back(p);
  }
  gate.global_s=start_global_s+minimum_progress;
  if (gate.peak_offset>rejoin_distance) {
    // Include the whole near-peak plateau, not just the first peak sample.
    for (const auto& p:matched)
      if (p.distance>=gate.peak_offset-0.05) gate.global_s=std::max(gate.global_s,p.s);
  }
  gate.valid=true;
  return gate;
}

inline bool earlyRejoinAligned(const EarlyRejoinGate& gate,
    const Projection& global, const Pose& robot, double distance, double heading) {
  return gate.valid && std::isfinite(global.distance) &&
      global.s+1e-8>=gate.global_s && global.distance<=distance &&
      std::abs(wrap(robot.heading-global.heading))<=heading;
}
} // namespace preview

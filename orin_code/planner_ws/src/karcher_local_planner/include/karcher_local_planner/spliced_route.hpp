#pragma once
#include <karcher_local_planner/early_rejoin.hpp>

namespace preview {
inline void appendRoutePoint(Route& route,Point p,double spacing) {
  if (route.p.empty()) { route.p.push_back(p); return; }
  const Point a=route.p.back();
  const double distance=norm(p-a);
  if (distance<0.001) return;
  const int count=std::max(1,static_cast<int>(std::ceil(distance/spacing)));
  for (int i=1;i<=count;++i) route.p.push_back(a+(p-a)*(static_cast<double>(i)/count));
}

// Preserve every original corner. Fixed-step resampling alone can cut across
// a polyline corner and would not be the same global geometry.
inline Route routeSlice(const Route& source,double begin,double end,double spacing) {
  if (source.p.size()<2 || !std::isfinite(spacing) || spacing<0.01)
    throw std::runtime_error("invalid route slice");
  begin=clamp(begin,0,source.s.back()); end=clamp(end,begin,source.s.back());
  Route output; output.p.push_back(source.at(begin).p);
  auto vertex=std::upper_bound(source.s.begin(),source.s.end(),begin+1e-8);
  for (std::size_t i=vertex-source.s.begin();i<source.p.size() && source.s[i]<end-1e-8;++i)
    appendRoutePoint(output,source.p[i],spacing);
  appendRoutePoint(output,source.at(end).p,spacing);
  output.measure(); return output;
}

struct SplicedRoute {
  Route full, detour;
  double join_s=0, global_join_s=0;
};

// Freeze one bypass plus a tangent-matched join, then append the original
// global polyline. The caller collision-validates the detour and join before
// installation. The distant global remainder remains a reference, not a claim
// that distant obstacles have already been observed.
inline SplicedRoute spliceRoute(const Route& candidate,const Route& global,
    double start_global_s,double minimum_progress,double rejoin_distance,
    double rejoin_heading,double join_length,double spacing,double max_length,
    double global_margin) {
  const auto gate=earlyRejoinGate(candidate,global,start_global_s,minimum_progress,
                                 rejoin_distance,max_length,global_margin);
  if (!gate.valid) throw std::runtime_error("splice cannot match forward global branch");
  for (std::size_t i=1;i<candidate.p.size();++i) {
    const auto start=candidate.at(std::max(0.0,candidate.s[i]-1e-6));
    const Pose join_start{candidate.p[i],start.heading};
    const auto match=global.project(join_start.p,std::max(0.0,gate.global_s-0.1),
                                    start_global_s+max_length+global_margin,join_start.heading,true);
    if (!std::isfinite(match.distance) || match.s+1e-8<gate.global_s ||
        match.distance>rejoin_distance ||
        std::abs(wrap(join_start.heading-match.heading))>rejoin_heading) continue;
    const double target_s=std::min(global.s.back(),match.s+join_length);
    const auto target=global.at(target_s);
    if (target_s-match.s<0.25) continue;
    SplicedRoute output;
    output.detour=routeSlice(candidate,0,candidate.s[i],spacing);
    const double tangent=std::max(norm(target.p-join_start.p),target_s-match.s);
    const Point a{std::cos(join_start.heading)*tangent,std::sin(join_start.heading)*tangent};
    const Point b{std::cos(target.heading)*tangent,std::sin(target.heading)*tangent};
    const int steps=std::max(4,static_cast<int>(std::ceil(2*tangent/spacing)));
    for (int j=1;j<=steps;++j) {
      const double t=static_cast<double>(j)/steps,t2=t*t,t3=t2*t;
      const Point p=join_start.p*(2*t3-3*t2+1)+a*(t3-2*t2+t)+
                    target.p*(-2*t3+3*t2)+b*(t3-t2);
      if (!finite(p)) throw std::runtime_error("nonfinite splice connector");
      appendRoutePoint(output.detour,p,spacing);
    }
    output.detour.measure();
    if (output.detour.s.back()>max_length) throw std::runtime_error("splice exceeds detour length budget");
    output.join_s=output.detour.s.back(); output.global_join_s=target_s;
    output.full=output.detour;
    // Keep original vertices and straight segments after the exact join point.
    auto vertex=std::upper_bound(global.s.begin(),global.s.end(),target_s+1e-8);
    for (std::size_t j=vertex-global.s.begin();j<global.p.size();++j)
      if (norm(global.p[j]-output.full.p.back())>=0.001) output.full.p.push_back(global.p[j]);
    if (output.full.p.size()>50000) throw std::runtime_error("spliced route point budget exceeded");
    output.full.measure(); return output;
  }
  throw std::runtime_error("no forward return point for global splice");
}
} // namespace preview

#pragma once
#include <karcher_local_planner/rollout_geometry.hpp>

namespace preview {
// Rear-origin rollouts are geometric references, not axle-state trajectories.
// Publish only a forward, front-origin connector plus the untouched rollout
// tail. Every published pose is subsequently checked with the FRONT footprint.
struct FrontPathConnection {
  std::vector<Pose> poses;
  double join_s=0, connector_length=0;
};

inline FrontPathConnection connectFrontToRollout(const std::vector<Pose>& rear,
    const Pose& front,double join_distance,double search_distance,double spacing,
    std::size_t max_points) {
  if (rear.size()<2 || !finite(front.p) || !std::isfinite(front.heading) ||
      !std::isfinite(join_distance) || join_distance<=0 ||
      !std::isfinite(search_distance) || search_distance<join_distance ||
      !std::isfinite(spacing) || spacing<0.01)
    throw std::runtime_error("invalid front connector input");
  Route reference;
  for (const auto& pose:rear) {
    if (!finite(pose.p) || !std::isfinite(pose.heading) ||
        (!reference.p.empty() && norm(pose.p-reference.p.back())<0.001))
      throw std::runtime_error("invalid rear rollout geometry");
    reference.p.push_back(pose.p);
  }
  reference.measure();
  const auto match=reference.project(front.p,0,reference.s.back(),front.heading,true);
  if (!std::isfinite(match.distance)) throw std::runtime_error("no forward rollout branch");
  const double begin=match.s+join_distance;
  const double end=std::min(match.s+search_distance,reference.s.back()-spacing);
  const Point forward{std::cos(front.heading),std::sin(front.heading)};
  const int attempts=begin<=end ? static_cast<int>(std::ceil((end-begin)/spacing))+1 : 0;
  for (int attempt=0; attempt<attempts; ++attempt) {
    const double join_s=std::min(begin+attempt*spacing,end);
    const Pose join=reference.at(join_s);
    const Point delta=join.p-front.p;
    if (dot(delta,forward)<join_distance ||
        std::abs(wrap(join.heading-front.heading))>PI/3) continue;
    const double tangent=norm(delta);
    const Point a=forward*tangent;
    const Point b=Point{std::cos(join.heading),std::sin(join.heading)}*tangent;
    // Bezier control-polygon projections are monotone: the entire Hermite
    // connector stays ahead and cannot double back behind the front axle.
    const Point control1=front.p+a*(1.0/3), control2=join.p-b*(1.0/3);
    if (dot(control2-control1,forward)<0) continue;
    const double max_derivative=3*std::max({norm(control1-front.p),
        norm(control2-control1),norm(join.p-control2)});
    const int steps=std::max(4,static_cast<int>(std::ceil(max_derivative/spacing)));
    FrontPathConnection result; result.join_s=join_s;
    result.poses.push_back(front);
    for (int i=1; i<=steps; ++i) {
      const double t=static_cast<double>(i)/steps,t2=t*t,t3=t2*t;
      const Point p=front.p*(2*t3-3*t2+1)+a*(t3-2*t2+t)+
                    join.p*(-2*t3+3*t2)+b*(t3-t2);
      const Point derivative=front.p*(6*t2-6*t)+a*(3*t2-4*t+1)+
                    join.p*(-6*t2+6*t)+b*(3*t2-2*t);
      if (!finite(p) || norm(derivative)<1e-8)
        throw std::runtime_error("degenerate front connector");
      const double step=norm(p-result.poses.back().p);
      if (step<0.001) throw std::runtime_error("duplicate front connector point");
      result.connector_length+=step;
      result.poses.push_back({p,std::atan2(derivative.y,derivative.x)});
    }
    // Preserve all original forward vertices, including the bypass return.
    auto vertex=std::upper_bound(reference.s.begin(),reference.s.end(),join_s+1e-8);
    for (std::size_t i=vertex-reference.s.begin();i<rear.size();++i) {
      if (norm(rear[i].p-result.poses.back().p)<0.001) continue;
      result.poses.push_back(rear[i]);
    }
    if (result.poses.size()>max_points)
      throw std::runtime_error("front connector point budget exceeded");
    return result;
  }
  throw std::runtime_error("no forward front_link connector");
}
} // namespace preview

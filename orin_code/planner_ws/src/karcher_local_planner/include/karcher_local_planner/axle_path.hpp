#pragma once
#include <karcher_local_planner/rollout_geometry.hpp>
#include <deque>

namespace preview {
// Front positions follow the supplied polyline. The rear position is the most
// recent continuous intersection of that polyline with a wheelbase-radius
// circle about the front. The initial rear->front span is measured vehicle pose.
class AxlePath {
  struct Node { Point p; double s; };
  std::deque<Node> trail_;
  double wheelbase_, rear_s_=0;
  Pose body_;
  Point rear_;
public:
  AxlePath(Point rear, Point front, double wheelbase):wheelbase_(wheelbase),rear_(rear) {
    const double length=norm(front-rear);
    if (!finite(rear) || !finite(front) || !std::isfinite(wheelbase) || wheelbase<=0 ||
        std::abs(length-wheelbase)>0.15)
      throw std::runtime_error("invalid axle TF/wheelbase");
    // Small TF/measurement discrepancies must not change the checking wheelbase.
    rear_=front+(rear-front)*(wheelbase/length);
    trail_.push_back({rear_,0}); trail_.push_back({front,wheelbase});
    body_={front,std::atan2(front.y-rear_.y,front.x-rear_.x)};
  }
  Pose pose() const { return body_; } // Reference remains front_link.
  Point rear() const { return rear_; }
  Pose advance(Point front) {
    if (!finite(front)) throw std::runtime_error("invalid front axle path point");
    const double step=norm(front-trail_.back().p);
    if (step<1e-9) return body_;
    if (step>0.151) throw std::runtime_error("axle path sample exceeds 0.15 m");
    trail_.push_back({front,trail_.back().s+step});
    bool found=false;
    Point rear;
    double progress=0;
    // Search backwards on a bounded, ordered branch; never select a distant
    // crossing or use arc-length separation as a substitute for wheelbase.
    for (std::size_t j=trail_.size()-1;j>0;--j) {
      const auto a=trail_[j-1], b=trail_[j];
      if (b.s+1e-7<rear_s_ || trail_.back().s-a.s>6*wheelbase_) break;
      const Point v=b.p-a.p, d=a.p-front;
      const double aa=dot(v,v), bb=2*dot(d,v), cc=dot(d,d)-wheelbase_*wheelbase_;
      const double discriminant=bb*bb-4*aa*cc;
      if (aa<1e-16 || discriminant < -1e-9) continue;
      const double square=std::sqrt(std::max(0.0,discriminant));
      for (double t:{(-bb+square)/(2*aa),(-bb-square)/(2*aa)}) {
        if (t < -1e-7 || t>1+1e-7) continue;
        t=clamp(t,0,1);
        const double s=a.s+t*(b.s-a.s);
        if (s+1e-7<rear_s_) continue;
        progress=s; rear=a.p+v*t; found=true; break;
      }
      if (found) break;
    }
    if (!found) throw std::runtime_error("no continuous rear axle association on path");
    const double heading=std::atan2(front.y-rear.y,front.x-rear.x);
    if (std::abs(wrap(heading-body_.heading))>0.2)
      throw std::runtime_error("discontinuous axle association on path");
    rear_=rear; rear_s_=progress; body_={front,heading};
    while (trail_.size()>2 && trail_[1].s<rear_s_-0.01) trail_.pop_front();
    if (trail_.size()>5000) throw std::runtime_error("axle path history exceeds budget");
    return body_;
  }
};
} // namespace preview

#pragma once
#include <geometry_msgs/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace preview {
constexpr double PI = 3.14159265358979323846;
struct Point { double x = 0, y = 0; };
inline Point operator+(Point a, Point b) { return {a.x+b.x, a.y+b.y}; }
inline Point operator-(Point a, Point b) { return {a.x-b.x, a.y-b.y}; }
inline Point operator*(Point a, double b) { return {a.x*b, a.y*b}; }
inline double dot(Point a, Point b) { return a.x*b.x+a.y*b.y; }
inline double norm(Point a) { return std::hypot(a.x, a.y); }
inline double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline bool finite(Point p) { return std::isfinite(p.x) && std::isfinite(p.y); }
inline std::string frame(std::string value) {
  while (!value.empty() && value.front() == '/') value.erase(0, 1);
  return value;
}
inline double yaw(const geometry_msgs::Quaternion& input) {
  tf2::Quaternion q;
  tf2::fromMsg(input, q);
  if (!std::isfinite(q.length2()) || q.length2() < 1e-12)
    throw std::runtime_error("invalid quaternion");
  q.normalize();
  double r, p, y;
  tf2::Matrix3x3(q).getRPY(r, p, y);
  return y;
}
struct Pose { Point p; double heading = 0; };
struct Projection {
  double s = 0, lateral = 0, heading = 0;
  double distance = std::numeric_limits<double>::infinity();
  std::size_t segment = 0;
};
struct Route {
  std::vector<Point> p;
  std::vector<double> s;
  void measure() {
    s.assign(p.size(), 0);
    for (std::size_t i=1; i<p.size(); ++i) s[i]=s[i-1]+norm(p[i]-p[i-1]);
  }
  Pose at(double distance) const {
    distance=clamp(distance, 0, s.back());
    std::size_t i=std::min(p.size()-2, static_cast<std::size_t>(
        std::upper_bound(s.begin(), s.end(), distance)-s.begin()-1));
    const Point delta=p[i+1]-p[i];
    const double t=(distance-s[i])/(s[i+1]-s[i]);
    return {p[i]+delta*t, std::atan2(delta.y, delta.x)};
  }
  Projection project(Point point, double lo=0,
                     double hi=std::numeric_limits<double>::infinity(),
                     double heading=0, bool check_heading=false) const {
    Projection result;
    if (p.size()<2 || hi<lo) return result;
    // Restrict repeated local searches using measured arc length.
    const auto lower=std::lower_bound(s.begin(),s.end(),lo);
    const std::size_t begin=lower==s.begin()?0:static_cast<std::size_t>(lower-s.begin()-1);
    const std::size_t end=std::min(p.size()-1,static_cast<std::size_t>(
        std::upper_bound(s.begin(),s.end(),hi)-s.begin()));
    for (std::size_t i=begin; i<end; ++i) {
      if (s[i+1]<lo || s[i]>hi) continue;
      const Point v=p[i+1]-p[i];
      const double h=std::atan2(v.y, v.x);
      if (check_heading && std::abs(wrap(h-heading))>PI/3) continue;
      const double t=clamp(dot(point-p[i], v)/dot(v,v), 0, 1);
      const Point error=point-(p[i]+v*t);
      const double d=norm(error);
      if (d<result.distance) {
        result.distance=d; result.s=s[i]+t*(s[i+1]-s[i]);
        result.lateral=-error.x*std::sin(h)+error.y*std::cos(h);
        result.heading=h; result.segment=i;
      }
    }
    return result;
  }
};
} // namespace preview

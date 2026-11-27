#pragma once
// Shared whole-footprint/cell SAT geometry for rollout and active collision checks.
#include <karcher_local_planner/rollout_geometry.hpp>
#include <nav_msgs/OccupancyGrid.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace preview {
using GridPolygon=std::array<Point,4>;
inline GridPolygon rectangle(const Pose& pose, double front, double back, double half_width) {
  GridPolygon polygon;
  const std::array<Point,4> local{{{front,half_width},{front,-half_width},
                                  {-back,-half_width},{-back,half_width}}};
  const double c=std::cos(pose.heading), s=std::sin(pose.heading);
  for (std::size_t i=0; i<4; ++i)
    polygon[i]=pose.p+Point{c*local[i].x-s*local[i].y, s*local[i].x+c*local[i].y};
  return polygon;
}
// Positive separating-axis gap is a conservative clearance estimate. A zero
// or negative maximum gap means the rectangles overlap (touch counts too).
inline double separation(const GridPolygon& a, const GridPolygon& b) {
  double maximum=-std::numeric_limits<double>::infinity();
  for (const GridPolygon* polygon : {&a, &b}) {
    for (int edge=0; edge<2; ++edge) {
      Point direction=(*polygon)[edge+1]-(*polygon)[edge];
      Point axis{-direction.y, direction.x};
      axis=axis*(1.0/norm(axis));
      double amin=dot(a[0],axis), amax=amin, bmin=dot(b[0],axis), bmax=bmin;
      for (int i=1; i<4; ++i) {
        amin=std::min(amin,dot(a[i],axis)); amax=std::max(amax,dot(a[i],axis));
        bmin=std::min(bmin,dot(b[i],axis)); bmax=std::max(bmax,dot(b[i],axis));
      }
      maximum=std::max(maximum,std::max(bmin-amax,amin-bmax));
    }
  }
  return maximum;
}

class ObstacleGridMap {
  nav_msgs::OccupancyGrid::ConstPtr message_;
  Pose origin_;
  std::size_t occupied_=0;
public:
  void assign(const nav_msgs::OccupancyGrid::ConstPtr& msg, const Pose& origin,
              std::size_t max_cells, int threshold) {
    const auto& info=msg->info;
    const uint64_t cells=static_cast<uint64_t>(info.width)*info.height;
    if (!info.width || !info.height || cells>max_cells || cells!=msg->data.size() ||
        !std::isfinite(info.resolution) || info.resolution<0.05 || info.resolution>1 ||
        !finite(origin.p) || !std::isfinite(origin.heading))
      throw std::runtime_error("invalid/budget-exceeding occupancy grid layout/origin");
    std::size_t occupied=0;
    for (const auto value:msg->data) {
      if (value < -1 || value>100) throw std::runtime_error("invalid grid occupancy value");
      if (value>=threshold) ++occupied;
    }
    message_=msg; origin_=origin; occupied_=occupied;
  }
  std::size_t occupiedCount() const { return occupied_; }
  // 0=clear of marked cells, 1=occupied overlap, 2=outside map bounds.
  // The caller validates stream health and acquisition time before every use.
  // Optional partial checking still reports uncovered space as 2, but gives
  // occupied cells inside the map priority. Execution checks remain strict.
  int check(const GridPolygon& body, GridPolygon& blocking, std::size_t& checks,
            std::size_t budget, int threshold, bool unknown_is_obstacle,
            bool check_partial_coverage=false) const {
    if (!message_) throw std::runtime_error("obstacle grid unavailable");
    const double c=std::cos(origin_.heading), s=std::sin(origin_.heading);
    GridPolygon local;
    double min_x=std::numeric_limits<double>::infinity(),min_y=min_x;
    double max_x=-min_x,max_y=-min_y;
    for (unsigned i=0; i<4; ++i) {
      const Point p=body[i]-origin_.p;
      local[i]={c*p.x+s*p.y,-s*p.x+c*p.y};
      min_x=std::min(min_x,local[i].x); max_x=std::max(max_x,local[i].x);
      min_y=std::min(min_y,local[i].y); max_y=std::max(max_y,local[i].y);
    }
    const auto& info=message_->info;
    const double r=info.resolution;
    const bool outside=min_x < -1e-8 || min_y < -1e-8 ||
        max_x>info.width*r+1e-8 || max_y>info.height*r+1e-8;
    if (outside && !check_partial_coverage) return 2;
    if (max_x < 0 || max_y < 0 || min_x > info.width*r || min_y > info.height*r)
      return 2;
    // Clamp before integer conversion, including for footprints far outside.
    min_x=std::max(0.0,min_x); min_y=std::max(0.0,min_y);
    max_x=std::min(info.width*r,max_x); max_y=std::min(info.height*r,max_y);
    const int x0=std::max(0,static_cast<int>(std::floor(min_x/r-1e-8)));
    const int y0=std::max(0,static_cast<int>(std::floor(min_y/r-1e-8)));
    const int x1=std::min(static_cast<int>(info.width)-1,static_cast<int>(std::floor(max_x/r+1e-8)));
    const int y1=std::min(static_cast<int>(info.height)-1,static_cast<int>(std::floor(max_y/r+1e-8)));
    for (int y=y0; y<=y1; ++y) for (int x=x0; x<=x1; ++x) {
      if (++checks>budget)
        throw std::runtime_error("grid collision-check budget exceeded");
      const int value=message_->data[static_cast<std::size_t>(y)*info.width+x];
      if (value<threshold && !(value<0 && unknown_is_obstacle)) continue;
      const auto cell=rectangle({{(x+0.5)*r,(y+0.5)*r},0},r/2,r/2,r/2);
      if (separation(local,cell)>1e-8) continue;
      for (unsigned i=0; i<4; ++i)
        blocking[i]=origin_.p+Point{c*cell[i].x-s*cell[i].y,s*cell[i].x+c*cell[i].y};
      return 1;
    }
    return outside ? 2 : 0;
  }
};
} // namespace preview

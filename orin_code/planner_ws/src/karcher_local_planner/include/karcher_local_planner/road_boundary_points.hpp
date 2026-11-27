#pragma once
#include <karcher_local_planner/rollout_geometry.hpp>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <map>
#include <cstring>
#include <algorithm>
#include <stdexcept>

namespace preview {
// Static XY evidence, indexed once per cloud. No point ordering, height,
// timestamp, LiDAR hit-count threshold or vehicle-return mask is applied.
class RoadBoundaryPoints {
  using Buckets=std::map<std::pair<int,int>,std::vector<Point>>;
  Buckets buckets_;
  std::size_t count_=0;
  static int bucket(double value) { return static_cast<int>(std::floor(value/2.0)); }
public:
  std::size_t size() const { return count_; }
  void assign(const sensor_msgs::PointCloud2& message,const std::string& map,std::size_t max_points) {
    std::string frame=message.header.frame_id;
    while (!frame.empty() && frame.front()=='/') frame.erase(0,1);
    if (frame!=map) throw std::runtime_error("road boundary must be in "+map+", received "+frame);
    const uint64_t count=static_cast<uint64_t>(message.width)*message.height;
    const uint16_t endian=1;
    const bool host_big=*reinterpret_cast<const uint8_t*>(&endian)==0;
    if (!count || count>max_points || !message.point_step || message.is_bigendian!=host_big ||
        static_cast<uint64_t>(message.width)*message.point_step>message.row_step ||
        static_cast<uint64_t>(message.row_step)*message.height>message.data.size())
      throw std::runtime_error("empty/invalid/budget-exceeding road boundary cloud");
    uint32_t offsets[2];
    for (unsigned axis=0;axis<2;++axis) {
      bool found=false;
      for (const auto& f:message.fields)
        if (f.name==(axis ? "y":"x") && f.datatype==sensor_msgs::PointField::FLOAT32 &&
            f.count==1 && static_cast<uint64_t>(f.offset)+4<=message.point_step) {
          offsets[axis]=f.offset;found=true;
        }
      if (!found) throw std::runtime_error("road boundary requires FLOAT32 XY fields");
    }
    Buckets next;
    std::size_t finite=0;
    for (uint32_t row=0;row<message.height;++row)
      for (uint32_t col=0;col<message.width;++col) {
        const auto* bytes=message.data.data()+static_cast<std::size_t>(row)*message.row_step+
                          static_cast<std::size_t>(col)*message.point_step;
        float xy[2];
        for (unsigned axis=0;axis<2;++axis) std::memcpy(&xy[axis],bytes+offsets[axis],4);
        if (!std::isfinite(xy[0]) || !std::isfinite(xy[1])) continue;
        if (std::abs(xy[0])>1e6 || std::abs(xy[1])>1e6)
          throw std::runtime_error("road boundary coordinate exceeds supported map bounds");
        next[{bucket(xy[0]),bucket(xy[1])}].push_back({xy[0],xy[1]});++finite;
      }
    if (!finite) throw std::runtime_error("road boundary has no finite XY points");
    buckets_.swap(next);count_=finite;
  }
  std::size_t rasterize(nav_msgs::OccupancyGrid& grid,double buffer) const {
    if (!count_) throw std::runtime_error("waiting for /Road_Boundary");
    const double r=grid.info.resolution;
    tf2::Quaternion q;tf2::fromMsg(grid.info.origin.orientation,q);
    double roll,pitch,yaw;tf2::Matrix3x3(q).getRPY(roll,pitch,yaw);
    const double c=std::cos(yaw),s=std::sin(yaw);
    const Point origin{grid.info.origin.position.x,grid.info.origin.position.y};
    const double w=grid.info.width*r,h=grid.info.height*r;
    double min_x=origin.x,max_x=origin.x,min_y=origin.y,max_y=origin.y;
    for (const Point p:std::vector<Point>{{0,0},{w,0},{w,h},{0,h}}) {
      const Point world=origin+Point{c*p.x-s*p.y,s*p.x+c*p.y};
      min_x=std::min(min_x,world.x);max_x=std::max(max_x,world.x);
      min_y=std::min(min_y,world.y);max_y=std::max(max_y,world.y);
    }
    std::size_t occupied=0;
    for (int bx=bucket(min_x-buffer);bx<=bucket(max_x+buffer);++bx)
      for (int by=bucket(min_y-buffer);by<=bucket(max_y+buffer);++by) {
        const auto found=buckets_.find({bx,by});
        if (found==buckets_.end()) continue;
        for (const Point point:found->second) {
          const Point d=point-origin;
          const double x=c*d.x+s*d.y,y=-s*d.x+c*d.y;
          if (x < -buffer || y < -buffer || x>w+buffer || y>h+buffer) continue;
          const int x0=std::max(0,static_cast<int>(std::floor((x-buffer)/r-1e-8)));
          const int x1=std::min(static_cast<int>(grid.info.width)-1,static_cast<int>(std::floor((x+buffer)/r+1e-8)));
          const int y0=std::max(0,static_cast<int>(std::floor((y-buffer)/r-1e-8)));
          const int y1=std::min(static_cast<int>(grid.info.height)-1,static_cast<int>(std::floor((y+buffer)/r+1e-8)));
          for (int iy=y0;iy<=y1;++iy) for (int ix=x0;ix<=x1;++ix) {
            const double dx=std::max({ix*r-x,0.0,x-(ix+1)*r});
            const double dy=std::max({iy*r-y,0.0,y-(iy+1)*r});
            if (dx*dx+dy*dy>buffer*buffer+1e-12) continue;
            auto& cell=grid.data[static_cast<std::size_t>(iy)*grid.info.width+ix];
            if (cell!=100) {cell=100;++occupied;}
          }
        }
      }
    return occupied;
  }
};
} // namespace preview

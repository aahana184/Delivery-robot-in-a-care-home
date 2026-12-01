#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace carehome_navigation
{
struct Point {double x, y;};
inline double squared(Point p) {return p.x*p.x+p.y*p.y;}
inline Point difference(Point a, Point b) {return {a.x-b.x,a.y-b.y};}
inline Point projection(Point p, Point a, Point b)
{
  const auto d=difference(b,a);const auto v=difference(p,a);const auto n=squared(d);
  const auto t=n>0 ? std::clamp((v.x*d.x+v.y*d.y)/n,0.,1.) : 0.;
  return {a.x+t*d.x,a.y+t*d.y};
}
inline double rectangle_distance_squared(Point a, Point b, double x, double y, double r)
{
  // Exact distance from a segment to a closed cell rectangle, not point samples.
  const auto d=difference(b,a);double low=0.,high=1.;bool intersects=true;
  for(int axis=0;axis<2;++axis) {
    const auto p=axis ? a.y:a.x;const auto v=axis ? d.y:d.x;const auto edge=axis ? y:x;
    if(std::abs(v)<1e-15) {if(p<edge || p>edge+r) {intersects=false;break;}}
    else {
      auto t0=(edge-p)/v,t1=(edge+r-p)/v;if(t0>t1) {std::swap(t0,t1);}
      low=std::max(low,t0);high=std::min(high,t1);if(low>high) {intersects=false;break;}
    }
  }
  if(intersects) {return 0.;}
  auto point_rect=[&](Point p) {return squared({std::max({x-p.x,0.,p.x-x-r}),
      std::max({y-p.y,0.,p.y-y-r})});};
  auto best=std::min(point_rect(a),point_rect(b));
  for(const Point corner:std::vector<Point>{{x,y},{x+r,y},{x,y+r},{x+r,y+r}}) {
    best=std::min(best,squared(difference(corner,projection(corner,a,b))));
  }
  return best;
}
struct ClearanceGrid
{
  int width=0,height=0;double resolution=0.,ox=0.,oy=0.,yaw=0.;std::vector<int8_t> data;
  bool valid() const
  {
    return width>0 && height>0 && std::isfinite(resolution) && resolution>0 &&
      std::isfinite(ox) && std::isfinite(oy) && std::isfinite(yaw) &&
      data.size()==static_cast<size_t>(width)*height;
  }
  Point local(Point p) const
  {
    const auto c=std::cos(yaw),s=std::sin(yaw),dx=p.x-ox,dy=p.y-oy;
    return {c*dx+s*dy,-s*dx+c*dy};
  }
  bool segment_clear(Point a, Point b, double radius) const
  {
    if(!valid() || !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) ||
      !std::isfinite(b.y) || !std::isfinite(radius) || radius<0) {return false;}
    a=local(a);b=local(b);
    if(std::min(a.x,b.x)<0 || std::min(a.y,b.y)<0 ||
      std::max(a.x,b.x)>=width*resolution || std::max(a.y,b.y)>=height*resolution ||
      radius>std::max(width,height)*resolution) {return false;}
    const int x0=std::floor((std::min(a.x,b.x)-radius)/resolution);
    const int x1=std::floor((std::max(a.x,b.x)+radius)/resolution);
    const int y0=std::floor((std::min(a.y,b.y)-radius)/resolution);
    const int y1=std::floor((std::max(a.y,b.y)+radius)/resolution);
    for(int y=y0;y<=y1;++y) {
      for(int x=x0;x<=x1;++x) {
        const bool free=x>=0 && y>=0 && x<width && y<height &&
          data[y*width+x]>=0 && data[y*width+x]<=20;
        if(!free && rectangle_distance_squared(a,b,x*resolution,y*resolution,resolution)
          <=radius*radius) {return false;}
      }
    }
    return true;
  }
  bool clear(Point p,double radius) const {return segment_clear(p,p,radius);}
};
inline std::string validate_path(const ClearanceGrid & grid, const std::vector<Point> & path,
  Point robot, double clearance, double stop_tolerance)
{
  if(path.empty() || !std::isfinite(clearance) || clearance<=0 ||
    !std::isfinite(stop_tolerance) || stop_tolerance<0) {return "invalid path or clearance";}
  for(auto p:path) {if(!std::isfinite(p.x) || !std::isfinite(p.y)) {return "nonfinite path";}}
  if(!grid.clear(path.back(),clearance+stop_tolerance)) {return "endpoint clearance";}
  if(!grid.clear(robot,clearance)) {return "current footprint clearance";}
  size_t next=0;Point closest=path.front();auto best=squared(difference(robot,closest));
  for(size_t i=1;i<path.size();++i) {
    const auto p=projection(robot,path[i-1],path[i]);const auto d=squared(difference(robot,p));
    if(d<best) {best=d;closest=p;next=i;}
  }
  if(!grid.segment_clear(robot,closest,clearance)) {return "path connection clearance";}
  for(size_t i=next;i<path.size();++i) {
    if(!grid.segment_clear(closest,path[i],clearance)) {return "remaining path clearance";}
    closest=path[i];
  }
  return "";
}
}  // namespace carehome_navigation

#pragma once
#include "carehome_navigation/path_clearance.hpp"
#include <array>

namespace carehome_navigation {
// Prove distance to witness rectangle <= distance to other rectangle over
// the WHOLE segment. Rectangle projection changes split it into quadratics;
// endpoints and an interior quadratic minimum exhaust each piece.
inline bool rectangle_dominates(Point a,Point b,Point witness,Point other,double r)
{
 const auto v=difference(b,a);std::vector<double> cuts{0.,1.};
 for(const auto cell:{witness,other})for(int axis=0;axis<2;++axis) {
  const double p=axis?a.y:a.x,d=axis?v.y:v.x,edge=axis?cell.y:cell.x;
  if(d!=0)for(double side:{edge,edge+r}) {const double t=(side-p)/d;if(t>0&&t<1)cuts.push_back(t);}
 }
 std::sort(cuts.begin(),cuts.end());
 auto coefficients=[&](Point cell,double t) {
  std::array<double,3> q{0.,0.,0.};
  for(int axis=0;axis<2;++axis) {
   const double p=axis?a.y:a.x,d=axis?v.y:v.x,edge=axis?cell.y:cell.x,z=p+t*d;
   if(z>=edge&&z<=edge+r)continue;
   const double offset=p-(z<edge?edge:edge+r);
   q[0]+=d*d;q[1]+=2*d*offset;q[2]+=offset*offset;
  }
  return q;
 };
 for(size_t i=1;i<cuts.size();++i) {
  const double lo=cuts[i-1],hi=cuts[i];if(hi==lo)continue;
  auto good=coefficients(witness,(lo+hi)/2),bad=coefficients(other,(lo+hi)/2);
  const double A=bad[0]-good[0],B=bad[1]-good[1],C=bad[2]-good[2];
  auto value=[&](double t){return (A*t+B)*t+C;};
  double minimum=std::min(value(lo),value(hi));
  if(A>0){const double t=-B/(2*A);if(t>lo&&t<hi)minimum=std::min(minimum,value(t));}
  const double roundoff=32*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(A)+std::abs(B)+std::abs(C));
  if(minimum < -roundoff)return false;
 }
 return true;
}
// A sufficient CONTINUOUS certificate, not endpoint/ray sampling. Squared
// distance to a rectangle is convex along a line. Nonnegative initial
// derivative proves it nondecreasing. An approached cell may be ignored only
// if a non-approached cell is provably closer throughout. Thus the minimum
// distance to the entire blocked-cell union (clamped at reserve) cannot fall.
inline bool transition_segment(const ClearanceGrid & g,Point a,Point b,double execution,double reserve)
{
 if(!std::isfinite(execution)||execution<=0||!std::isfinite(reserve)||reserve<execution)return false;
 if(!g.segment_clear(a,b,execution))return false;
 if(g.clear(a,reserve))return g.segment_clear(a,b,reserve);
 a=g.local(a);b=g.local(b);const auto v=difference(b,a);const auto r=g.resolution;
 // NavFn's first point can differ from TF by coordinate roundoff. Its exact
 // execution swept disk was checked above; do not infer an approach direction
 // from a sub-ULP connector. This is not a metric safety allowance.
 const double roundoff=16*std::numeric_limits<double>::epsilon()*
   std::max({1.,std::abs(a.x),std::abs(a.y),std::abs(b.x),std::abs(b.y)});
 if(std::hypot(v.x,v.y)<=roundoff)return true;
 const int x0=std::floor((std::min(a.x,b.x)-reserve)/r),x1=std::floor((std::max(a.x,b.x)+reserve)/r);
 const int y0=std::floor((std::min(a.y,b.y)-reserve)/r),y1=std::floor((std::max(a.y,b.y)+reserve)/r);
 auto certify=[&](Point u,Point w) {
 const auto v=difference(w,u);
 std::vector<Point> increasing,approaching;
 for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x) {
  if(x>=0&&y>=0&&x<g.width&&y<g.height&&g.data[y*g.width+x]>=0&&g.data[y*g.width+x]<=20)continue;
  const double left=x*r,bottom=y*r;
  if(rectangle_distance_squared(u,w,left,bottom,r)>reserve*reserve)continue;
  const Point away{u.x-std::clamp(u.x,left,left+r),u.y-std::clamp(u.y,bottom,bottom+r)};
  (away.x*v.x+away.y*v.y<0?approaching:increasing).push_back({left,bottom});
 }
 for(const auto cell:approaching) {
  bool dominated=false;
  for(const auto witness:increasing)if(rectangle_dominates(u,w,witness,cell,r)){dominated=true;break;}
  if(!dominated)return false;
 }
 return true;
 };
 if(certify(a,b))return true;
 // A closest-cell witness may change at a grid boundary (even a sub-micron
 // boundary from float32 resolution). Split there, retaining a continuous
 // certificate on every closed piece, rather than requiring one witness to
 // dominate on both sides. The full swept execution disk remains checked above.
 std::vector<double> cuts{0.,1.};
 for(int axis=0;axis<2;++axis) {
  const double p=axis?a.y:a.x,q=axis?b.y:b.x,d=q-p;
  if(d==0)continue;
  for(int k=std::floor(std::min(p,q)/r)+1;k<=std::floor(std::max(p,q)/r);++k) {
   const double t=(k*r-p)/d;if(t>0&&t<1)cuts.push_back(t);
  }
 }
 std::sort(cuts.begin(),cuts.end());
 for(size_t i=1;i<cuts.size();++i) {
  if(cuts[i]==cuts[i-1])continue;
  const Point u{a.x+cuts[i-1]*v.x,a.y+cuts[i-1]*v.y},w{a.x+cuts[i]*v.x,a.y+cuts[i]*v.y};
  if(!certify(u,w))return false;
 }
 return true;
}
struct PlanningCheck {std::string reason;bool transition=false;double transition_length=0.;};
inline PlanningCheck validate_planning_path(const ClearanceGrid & slam,const ClearanceGrid & master,
 const std::vector<Point> & path,Point robot,double execution,double margin,double stopping,double budget)
{
 if(!std::isfinite(margin)||margin<0||!std::isfinite(budget)||budget<0)
  return {"invalid transition parameters"};
 // Preserve all original swept execution and stopping constraints first.
 for(const auto * g:{&slam,&master}) {
  const auto error=validate_path(*g,path,robot,execution,stopping);
  if(!error.empty())return {error};
  if(!g->clear(path.back(),execution+std::max(margin,stopping)))return {"endpoint clearance"};
 }
 const double reserve=execution+margin;
 if(!std::isfinite(reserve))return {"invalid planning reserve"};
 auto full=[&](Point p){return slam.clear(p,reserve)&&master.clear(p,reserve);};
 if(full(robot)) {
  for(const auto * g:{&slam,&master}) {
   const auto error=validate_path(*g,path,robot,reserve,std::max(0.,stopping-margin));
   if(!error.empty())return {error};
  }
  return {};
 }
 // Same remaining-path projection convention as the independent execution
 // guard, but explicitly include and validate the robot-to-polyline connector.
 size_t next=0;Point closest=path.front();double best=squared(difference(robot,closest));
 for(size_t i=1;i<path.size();++i) {
  const auto p=projection(robot,path[i-1],path[i]);const auto d=squared(difference(robot,p));
  if(d<best){best=d;closest=p;next=i;}
 }
 std::vector<Point> route{robot,closest};route.insert(route.end(),path.begin()+next,path.end());
 bool reached=false;double used=0.;
 for(size_t i=1;i<route.size();++i) {
  const auto a=route[i-1],b=route[i];const double length=std::sqrt(squared(difference(b,a)));
  if(reached) {
   if(!slam.segment_clear(a,b,reserve)||!master.segment_clear(a,b,reserve))return {"remaining planning clearance"};
   continue;
  }
  if(length==0)continue;
  const double remaining=budget-used;
  if(remaining<=0)return {"start transition distance exhausted",true,used};
  const double part=std::min(length,remaining),f=part/length;
  const Point c{a.x+f*(b.x-a.x),a.y+f*(b.y-a.y)};
  if(!transition_segment(slam,a,c,execution,reserve)||!transition_segment(master,a,c,execution,reserve))
   return {"start transition approaches obstacle or is obstructed",true,used};
  if(full(c)) {
   double low=0.,high=f;
   for(int iteration=0;iteration<24;++iteration) {
    const double mid=(low+high)/2.;const Point p{a.x+mid*(b.x-a.x),a.y+mid*(b.y-a.y)};
    if(full(p))high=mid;else low=mid;
   }
   const Point join{a.x+high*(b.x-a.x),a.y+high*(b.y-a.y)};
   used+=high*length;
   reached=true;
   if(!slam.segment_clear(join,b,reserve)||!master.segment_clear(join,b,reserve))return {"remaining planning clearance",true,used};
  } else {
   used+=part;
   if(part<length)return {"start transition distance exhausted",true,used};
  }
 }
 if(!reached)return {"start transition does not establish reserve",true,used};
 return {"",true,used};
}
} // namespace carehome_navigation

#pragma once
#include "carehome_navigation/start_transition.hpp"
#include <array>
#include <deque>
#include <functional>
namespace carehome_navigation {
// Negative-only native geometry memo. Exact coordinates retain submillimetre
// safety crossings; a failure never grants admission or rejects other joins.
// The caller invalidates entries whenever either complete grid changes.
struct RejectedConnectorMemo {
 using Key=std::array<double,6>;
 std::deque<Key> rejected;uint64_t slam_version=0,master_version=0;
 size_t hits=0,evaluations=0;bool seen=false;
 void observe_grids(uint64_t slam,uint64_t master) {
  if(!seen||slam!=slam_version||master!=master_version)rejected.clear();
  seen=true;slam_version=slam;master_version=master;
 }
 bool clear(const ClearanceGrid & slam,const ClearanceGrid & master,Point a,Point b,double execution,double reserve) {
  const Key key{{a.x,a.y,b.x,b.y,execution,reserve}};
  if(std::find(rejected.begin(),rejected.end(),key)!=rejected.end()){++hits;return false;}
  ++evaluations;
  if(transition_segment(slam,a,b,execution,reserve)&&transition_segment(master,a,b,execution,reserve))return true;
  if(rejected.size()==128)rejected.pop_front();rejected.push_back(key);return false;
 }
};
struct ConnectedPath {
 std::vector<Point> points;PlanningCheck verdict;int join_index=-1;size_t alternatives_checked=0;
 std::string original_reason;
};
// Construct the path the controller will actually receive. A nearest-polyline
// projection is not necessarily a valid connection to a quantized NavFn start.
// Try forward, reserve-safe waypoints inside the remaining distance budget;
// independently certify the complete new prefix AND the untouched suffix.
inline ConnectedPath connect_path_start(const ClearanceGrid & slam,const ClearanceGrid & master,
 const std::vector<Point> & raw,Point robot,double execution,double margin,double stopping,double budget,
 RejectedConnectorMemo * memo=nullptr,const std::function<bool()> &stop={})
{
 if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
 ConnectedPath result{raw,validate_planning_path(slam,master,raw,robot,execution,margin,stopping,budget)};
 if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
 result.original_reason=result.verdict.reason;
 if(result.verdict.reason.empty()||raw.empty()||!slam.clear(robot,execution)||!master.clear(robot,execution))return result;
 const double reserve=execution+margin,endpoint=execution+std::max(margin,stopping);
 if(!std::isfinite(reserve)||!std::isfinite(budget)||budget<0||!slam.clear(raw.back(),endpoint)||!master.clear(raw.back(),endpoint))return result;
 // Necessary feasibility only: no connector can repair its untouched tail.
 // Prune invalid suffixes once; still fully validate every surviving path.
 std::vector<bool> tail_safe(raw.size(),false);tail_safe.back()=true;
 for(size_t j=raw.size()-1;j>0;--j){
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  tail_safe[j-1]=tail_safe[j]&&slam.segment_clear(raw[j-1],raw[j],reserve)&&master.segment_clear(raw[j-1],raw[j],reserve);
 }
 size_t next=0;double best=squared(difference(robot,raw.front()));
 for(size_t i=1;i<raw.size();++i){const auto p=projection(robot,raw[i-1],raw[i]);const auto d=squared(difference(robot,p));if(d<best){best=d;next=i;}}
 for(size_t i=next;i<raw.size();++i) {
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  if(!tail_safe[i] || std::sqrt(squared(difference(raw[i],robot)))>budget || !slam.clear(raw[i],reserve)||!master.clear(raw[i],reserve))continue;
  ++result.alternatives_checked;
  if(memo&&!memo->clear(slam,master,robot,raw[i],execution,reserve))continue;
  std::vector<Point> connected{robot};connected.insert(connected.end(),raw.begin()+i,raw.end());
  const auto verdict=validate_planning_path(slam,master,connected,robot,execution,margin,stopping,budget);
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  if(verdict.reason.empty()){result.points=std::move(connected);result.verdict=verdict;result.join_index=static_cast<int>(i);return result;}
 }
 // A raw NavFn prefix can head away from a nearby valid reserve exit. Search
 // only observed cell centres inside the SAME remaining allowance. Both the
 // complete initial sweep and the reserved connection to the untouched suffix
 // require native certificates; cell/waypoint distance is just a prefilter.
 std::vector<std::pair<double,Point>> seeds;
 const auto local=slam.local(robot);const double r=slam.resolution;
 const int x0=std::max(0,int(std::floor((local.x-budget)/r))),x1=std::min(slam.width-1,int(std::floor((local.x+budget)/r)));
 const int y0=std::max(0,int(std::floor((local.y-budget)/r))),y1=std::min(slam.height-1,int(std::floor((local.y+budget)/r)));
 for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x) {
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  const double lx=(x+.5)*r,ly=(y+.5)*r,c=std::cos(slam.yaw),s=std::sin(slam.yaw);
  Point p{slam.ox+c*lx-s*ly,slam.oy+s*lx+c*ly};const double d=std::hypot(p.x-robot.x,p.y-robot.y);
  if(d<=budget&&slam.clear(p,reserve)&&master.clear(p,reserve))seeds.push_back({d,p});
 }
 std::sort(seeds.begin(),seeds.end(),[](const auto &a,const auto &b){return a.first<b.first;});
 for(const auto &seed:seeds) {
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  const auto p=seed.second;
  if(memo ? !memo->clear(slam,master,robot,p,execution,reserve) :
     (!transition_segment(slam,robot,p,execution,reserve)||!transition_segment(master,robot,p,execution,reserve)))continue;
  for(size_t i=next;i<raw.size();++i) {
  if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
   if(!tail_safe[i] || !slam.clear(raw[i],reserve)||!master.clear(raw[i],reserve)||
      !slam.segment_clear(p,raw[i],reserve)||!master.segment_clear(p,raw[i],reserve))continue;
   ++result.alternatives_checked;
   std::vector<Point> connected{robot,p};connected.insert(connected.end(),raw.begin()+i,raw.end());
   const auto verdict=validate_planning_path(slam,master,connected,robot,execution,margin,stopping,budget);
   if(stop&&stop())return {raw,{"CANDIDATE_TIMEOUT: geometry work bound exceeded"}};
  if(verdict.reason.empty()){result.points=std::move(connected);result.verdict=verdict;result.join_index=static_cast<int>(i);return result;}
  }
 }
 return result; // no certificate: preserve the failure, never submit raw to FollowPath
}
struct TrackingConnection {PlanningCheck verdict;double deviation=0.;};
// Only for an already ADMITTED explicit prefix rooted at path.front(). The
// commanded path still has its complete original monotone-prefix/reserved-tail
// certificate. Tracking need not re-command a shortest perpendicular projection.
// Independently prove the entire actual robot-to-path swept connection at the
// execution disk, cap deviation by the existing planning allowance, and retain
// the remaining odometry-distance budget to the certified reserve exit.
inline TrackingConnection validate_tracking_connection(const ClearanceGrid & slam,const ClearanceGrid & master,
 const std::vector<Point> & path,Point robot,double execution,double margin,double stopping,
 double admitted_budget,double remaining_budget)
{
 if(path.empty()||!std::isfinite(remaining_budget)||remaining_budget<0)return {{"invalid tracking connection"}};
 const auto certificate=validate_planning_path(slam,master,path,path.front(),execution,margin,stopping,admitted_budget);
 if(!certificate.reason.empty())return {certificate};
 for(const auto *g:{&slam,&master}){const auto error=validate_path(*g,path,robot,execution,stopping);if(!error.empty())return {{error}};}
 Point closest=path.front();double best=squared(difference(robot,closest)),arc=0.,progress=0.;
 for(size_t i=1;i<path.size();++i) {
  const auto p=projection(robot,path[i-1],path[i]);const auto d=squared(difference(robot,p));
  if(d<best){best=d;closest=p;progress=arc+std::sqrt(squared(difference(p,path[i-1])));}
  arc+=std::sqrt(squared(difference(path[i],path[i-1])));
 }
 const double deviation=std::sqrt(best);
 if(deviation>margin)return {{"tracking connection exceeds planning allowance"},deviation};
 const double needed=deviation+std::max(0.,certificate.transition_length-progress);
 if(needed>remaining_budget)return {{"tracking connection distance exhausted",true,needed},deviation};
 return {{"",true,needed},deviation};
}

}

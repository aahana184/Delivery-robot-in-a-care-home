#pragma once
#include "carehome_navigation/command_sweep.hpp"
#include "carehome_navigation/path_connection.hpp"
namespace carehome_navigation {
// Shared development contract; controller startup checks profile compatibility.
inline constexpr double transition_speed_mps=.05;
inline constexpr double transition_lease_s=1.;
inline constexpr double transition_stop_s=1.;
struct StoppingMotion {double v=0.,w=0.;};
inline double stopping_allowance(const std::vector<StoppingMotion> &motions) {
 double speed=transition_speed_mps;
 for(const auto &m:motions){if(!std::isfinite(m.v)||!std::isfinite(m.w))return std::numeric_limits<double>::quiet_NaN();speed=std::max(speed,std::abs(m.v));}
 return speed*transition_stop_s;
}
inline std::string stopping_start_reason(const ClearanceGrid &slam,const ClearanceGrid &master,
 Point robot,double yaw,double execution,double margin,double allowance,double remaining,
 bool authority_full,const std::vector<StoppingMotion> &motions)
{
 const std::string blocked="BLOCKED_START: ";
 if(!std::isfinite(allowance)||allowance<transition_speed_mps*transition_stop_s||!std::isfinite(remaining)||remaining<0)
  return blocked+"invalid stopping allowance or transition budget";
 if(!transition_start_clear(slam,master,robot,execution,allowance/transition_stop_s,transition_stop_s))
  return blocked+"insufficient transition stopping clearance";
 const bool full=slam.clear(robot,execution+margin)&&master.clear(robot,execution+margin);
 if((!full||!authority_full)&&transition_speed_mps*transition_lease_s+allowance>remaining)
  return blocked+"command lease and stopping distance exceed remaining transition budget";
 for(const auto &m:motions){
  const auto check=command_sweep(slam,master,robot,yaw,m.v,m.w,transition_lease_s,
   execution+allowance,std::max(0.,margin-allowance),false,std::max(0.,remaining-allowance),!authority_full);
  if(!check.safe)return blocked+"incoming stopping sweep: "+check.reason;
 }
 return {};
}
inline ConnectedPath connect_stopping_path(const ClearanceGrid &slam,const ClearanceGrid &master,
 const std::vector<Point> &path,Point robot,double execution,double margin,double stopping,
 double remaining,double allowance,RejectedConnectorMemo *memo=nullptr,const std::function<bool()> &stop={})
{
 const bool full=slam.clear(robot,execution+margin)&&master.clear(robot,execution+margin);
 const auto reason=stopping_start_reason(slam,master,robot,0.,execution,margin,allowance,remaining,full,{});
 if(!reason.empty())return {path,{reason}};
 // Preserve normal reserve/endpoint disks, protect the ENTIRE connector, and
 // reserve stopping displacement from the same authoritative distance ledger.
 return connect_path_start(slam,master,path,robot,execution+allowance,
  std::max(0.,margin-allowance),std::max(0.,stopping-allowance),std::max(0.,remaining-allowance),memo,stop);
}
inline std::string stopping_path_reason(const ClearanceGrid &slam,const ClearanceGrid &master,
 const std::vector<Point> &path,Point robot,double execution,double stopping,double allowance,
 double margin=.1,double remaining=std::numeric_limits<double>::infinity(),double admitted_budget=.5)
{
 if(!std::isfinite(allowance)||allowance<transition_speed_mps*transition_stop_s)return "invalid path stopping allowance";
 // Already constructed path: never silently give RPP a different connector.
 for(const auto *g:{&slam,&master}){
  const auto reason=validate_path(*g,path,robot,execution+allowance,std::max(0.,stopping-allowance));
  if(!reason.empty())return "stopping connector: "+reason;
 }
 if(std::isfinite(remaining)&&!(slam.clear(robot,execution+margin)&&master.clear(robot,execution+margin))){
  const auto track=validate_tracking_connection(slam,master,path,robot,execution,margin,stopping,admitted_budget,std::max(0.,remaining-allowance));
  if(!track.verdict.reason.empty())return "stopping connector: "+track.verdict.reason;
 }
 return {};
}
}

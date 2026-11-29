#pragma once
#include "carehome_navigation/start_transition.hpp"

namespace carehome_navigation {
struct CommandSweep {bool safe=false;std::string reason;double length=0.;};
// Before even rotating, reserve a direction-independent stopping displacement.
// The circular footprint is yaw invariant; later translation must not inherit
// an admission based only on a stationary zero-twist command.
inline bool transition_start_clear(const ClearanceGrid &slam,const ClearanceGrid &master,
 Point robot,double execution,double speed_bound,double stop_budget)
{
 if(!std::isfinite(speed_bound)||speed_bound<0||!std::isfinite(stop_budget)||stop_budget<=0||
    !std::isfinite(execution)||execution<=0)return false;
 const double radius=execution+speed_bound*stop_budget;
 return std::isfinite(radius)&&slam.clear(robot,radius)&&master.clear(robot,radius);
}
// Frozen-grid certificate of a generated body-frame constant-twist command,
// including its protective stopping horizon. Arc chords are enlarged by their
// exact sagitta; checking endpoints alone cannot authorize a curved motion.
inline CommandSweep command_sweep(const ClearanceGrid &slam,const ClearanceGrid &master,
 Point robot,double yaw,double v,double w,double horizon,double execution,double margin,bool monotone,
 double remaining=std::numeric_limits<double>::infinity(),bool require_whole_budget=false)
{
 for(double x:{robot.x,robot.y,yaw,v,w,horizon,execution,margin})
  if(!std::isfinite(x))return {false,"invalid command/stopping sweep"};
 if(horizon<=0||execution<=0||margin<0)return {false,"invalid command/stopping sweep"};
 if(std::isnan(remaining)||remaining<0)return {false,"invalid command transition budget"};
 if(!slam.clear(robot,execution)||!master.clear(robot,execution))return {false,"current command footprint clearance"};
 const double angle=std::abs(w*horizon),length=std::abs(v*horizon);
 // A predicted crossing can be narrower than the authority's observations.
 // Until actual reserve is confirmed, the ENTIRE lease must fit the remaining
 // distance (the caller has already reserved its stopping displacement).
 if((require_whole_budget||!slam.clear(robot,execution+margin)||!master.clear(robot,execution+margin))&&length>remaining)
  return {false,"command/stopping transition budget",length};
 const double steps=std::max({1.,std::ceil(angle/.02),std::ceil(length/.005)});
 if(steps>4096)return {false,"unbounded command/stopping sweep"};
 const size_t count=static_cast<size_t>(steps);const double dt=horizon/count;
 const double sagitta=std::abs(w)>1e-12 ? std::abs(v/w)*(1.-std::cos(std::abs(w*dt)/2.)) : 0.;
 Point previous=robot;
 for(size_t i=1;i<=count;++i){
  const double t=i*dt;Point next;
  if(std::abs(w)>1e-12)next={robot.x+v/w*(std::sin(yaw+w*t)-std::sin(yaw)),robot.y-v/w*(std::cos(yaw+w*t)-std::cos(yaw))};
  else next={robot.x+v*t*std::cos(yaw),robot.y+v*t*std::sin(yaw)};
  for(const auto *g:{&slam,&master}){
   if(!g->segment_clear(previous,next,execution+sagitta))return {false,"command/stopping swept clearance",length};
   if(monotone&&!transition_segment(*g,previous,next,execution+sagitta,execution+margin+sagitta))
    return {false,"command approaches obstacle during start transition",length};
  }
  previous=next;
 }
 return {true,"",length};
}
}

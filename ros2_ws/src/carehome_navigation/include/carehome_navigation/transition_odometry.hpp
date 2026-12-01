#pragma once
#include <cstdint>
#include "carehome_navigation/path_clearance.hpp"
namespace carehome_navigation {
// Distance evidence for the privileged below-reserve episode. A discontinuity
// changes generation; a later valid sample cannot repair an active episode.
struct TransitionOdometry {
 bool seen=false,valid=false;int64_t stamp=0;Point point{};
 double distance=0.;uint64_t generation=0;
 void invalidate(){valid=false;++generation;}
 void update(int64_t time,Point p) {
  if(time<=0||!std::isfinite(p.x)||!std::isfinite(p.y)){invalidate();return;}
  if(seen&&time<stamp){invalidate();return;}
  if(seen&&time==stamp){if(p.x!=point.x||p.y!=point.y)invalidate();return;}
  const bool gap=seen&&time-stamp>100000000; // five expected 50 Hz samples
  if(seen)distance+=std::hypot(p.x-point.x,p.y-point.y);
  seen=true;stamp=time;point=p;valid=true;
  if(gap)invalidate();
 }
};
struct TransitionState {
 bool valid=false,full_reserve=false;double traveled=0.,remaining=0.;uint64_t episode=0;
};
// One process owns this ledger for selection AND execution admission. Goal,
// path and cancellation events have no reset operation. Only fresh evidence
// of full reserve can end a valid below-reserve episode.
struct TransitionBudget {
 bool active=false;double start=0.,limit=0.;uint64_t generation=0,serial=0;
 TransitionState observe(const TransitionOdometry & odom,bool full,bool covered,bool usable,double requested) {
  TransitionState s;s.full_reserve=full;s.episode=serial;
  if(!std::isfinite(requested)||requested<=0)return s;
  if(limit==0)limit=requested;
  if(requested!=limit)return s;
  s.traveled=active?odom.distance-start:0.;s.remaining=std::max(0.,limit-s.traveled);
  if(!usable||!covered||!odom.valid||(active&&generation!=odom.generation)||s.traveled>limit)return s;
  if(full)active=false;
  else if(!active){active=true;start=odom.distance;generation=odom.generation;++serial;s.traveled=0.;s.remaining=limit;}
  s.episode=serial;s.valid=true;return s;
 }
};
}

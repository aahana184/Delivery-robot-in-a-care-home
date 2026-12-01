// Synthetic map/route checks, not real navigation evidence.
#include <cassert>
#include <iostream>
#include <fstream>
#include "carehome_navigation/start_transition.hpp"
#include "carehome_navigation/transition_odometry.hpp"
using namespace carehome_navigation;
int main(int argc,char **argv) {
 if(argc>1) {
  std::ifstream in(argv[1]);auto read=[&]() {ClearanceGrid g;in>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;
    g.data.resize(g.width*g.height);for(auto & value:g.data){int x;in>>x;value=x;}return g;};
  auto slam=read(),master=read();Point robot;in>>robot.x>>robot.y;int count;in>>count;
  std::vector<Point> points(count);for(auto & p:points)in>>p.x>>p.y;
  auto check=validate_planning_path(slam,master,points,robot,.22,.1,.2,.5);
  std::cout<<check.reason<<" join="<<check.transition_length<<"\n";
  return check.reason.empty()&&check.transition&&check.transition_length<=.5?0:1;
 }

 TransitionOdometry o;
 o.update(1000000000,{0,0});o.update(1020000000,{.1,0});
 assert(o.valid&&std::abs(o.distance-.1)<1e-9&&o.generation==0);
 o.update(1020000000,{.1,0});assert(o.generation==0); // exact duplicate
 o.update(1020000000,{.2,0});assert(!o.valid&&o.generation==1);
 o.update(1040000000,{.2,0});assert(o.valid);
 o.update(1030000000,{.3,0});assert(!o.valid&&o.generation==2&&o.stamp==1040000000);
 o.update(1060000000,{.3,0});assert(o.valid);
 o.update(1260000000,{.4,0});assert(!o.valid&&o.generation==3); // missing motion evidence
 o.update(1280000000,{.5,0});assert(o.valid&&o.generation==3);
 o.update(1300000000,{0,0});assert(std::abs(o.distance-1.0)<1e-9); // out/back distance, not displacement
 ClearanceGrid g{100,80,.05,-1.,-2.,0.,std::vector<int8_t>(8000,0)};
 for(int y=0;y<80;++y)for(int x=0;x<11;++x)g.data[y*100+x]=100;
 // Approaching a farther wall cell is harmless ONLY when a continuously
 // closer, non-approached cell dominates it. The union clearance increases.
 assert(transition_segment(g,{-.21,.02},{-.20,0},.22,.32));
 assert(transition_segment(g,{-.21,.02},{-.21,-.02},.22,.32));
 const Point p{-.15,0};
 assert(g.clear(p,.22)&&!g.clear(p,.32));
 const std::vector<Point> away{p,{.8,0}};
 auto check=validate_planning_path(g,g,away,p,.22,.1,.2,.5);
 assert(check.reason.empty()&&check.transition&&check.transition_length<=.5);
 assert(validate_planning_path(g,g,{{p.x-4e-16,-4e-16},{.8,0}},p,.22,.1,.2,.5).reason.empty());
 assert(!validate_planning_path(g,g,{p,{p.x-1e-6,0},{.8,0}},p,.22,.1,.2,.5).reason.empty());
 assert(!validate_planning_path(g,g,away,{-.24,0},.22,.1,.2,.5).reason.empty());
 assert(!validate_planning_path(g,g,{p,{-.16,.2},{.8,0}},p,.22,.1,.2,.5).reason.empty());
 // Both endpoints safe, intermediate footprint intersects an occupied cell.
 auto blocked=g;blocked.data[40*100+24]=100;
 assert(blocked.clear(p,.22)&&blocked.clear({.9,0},.22));
 assert(!validate_planning_path(blocked,g,{p,{.9,0}},p,.22,.1,.2,.5).reason.empty());
 // A newly approached obstacle remains unsafe even with nominal clearance;
 // its distance eventually beats the previous wall, so no witness dominates.
 auto approach=g;approach.data[45*100+32]=100;
 assert(approach.segment_clear(p,{.9,0},.22));
 assert(!transition_segment(approach,p,{.9,0},.22,.32));
 // A shorter remaining budget cannot be renewed by changing the path stamp.
 assert(!validate_planning_path(g,g,away,p,.22,.1,.2,.01).reason.empty());
 auto narrow=g;for(int y=0;y<80;++y)for(int x=0;x<100;++x)
   narrow.data[y*100+x]=(y<34||y>45)?100:0;
 assert(narrow.clear({0,0},.22));
 assert(!validate_planning_path(narrow,narrow,{{0,0},{1.,0}},{0,0},.22,.1,.2,.5).reason.empty());
 // Rest of path and stopping disk remain mandatory AFTER the transition.
 auto later=g;later.data[40*100+32]=100;
 assert(!validate_planning_path(later,g,{p,{.2,0},{1.,0}},p,.22,.1,.2,.5).reason.empty());
 // Unknown in either independent grid cannot be crossed.
 auto unknown=g;unknown.data[40*100+13]=-1;
 assert(!validate_planning_path(g,unknown,away,p,.22,.1,.2,.5).reason.empty());
 std::cout<<"bounded planning transition geometry passed\n";
}

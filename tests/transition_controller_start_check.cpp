// Portable frozen real SLAM/master/path incident; not a mocked action success.
#include <cassert>
#include <iostream>
#include "carehome_navigation/command_sweep.hpp"
using namespace carehome_navigation;
ClearanceGrid read(){ClearanceGrid g;std::cin>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;g.data.resize(g.width*g.height);for(auto &v:g.data){int n;std::cin>>n;v=n;}return g;}
int main(){auto slam=read(),master=read();Point robot,cross;int count;std::cin>>robot.x>>robot.y>>cross.x>>cross.y>>count;std::vector<Point> path(count);for(auto &p:path)std::cin>>p.x>>p.y;
 assert(slam.clear(robot,.22)&&master.clear(robot,.22));
 assert(validate_planning_path(slam,master,path,robot,.22,.1,.2,.3830021487044615).reason.empty());
 // The historical0.223977m start cannot contain the configured controller's
 // possible stopping displacement. It must be refused BEFORE any motion.
 assert(!transition_start_clear(slam,master,robot,.22,.05,1.));
 // Stopped rotations must not authorize subsequent unchecked translation.
 assert(!transition_start_clear(slam,master,robot,.22,.05,.1));
 ClearanceGrid free{200,200,.01,-1.,-1.,0.,std::vector<int8_t>(40000,0)};
 free.data[79*200+111]=100;assert(!transition_start_clear(free,free,{0,0},.22,.05,1.));
 assert(transition_start_clear(free,free,{0,.1},.22,.05,1.));
 // Stopping containment is required independently in both grids, including
 // unknown cells; it is not a check of the nominal endpoint or body radius.
 auto unknown=free;unknown.data[100*200+121]=-1;
 assert(free.clear({0,.1},.27)&&unknown.clear({0,.1},.22));
 assert(!transition_start_clear(free,unknown,{0,.1},.22,.05,1.));
 assert(!transition_start_clear(unknown,free,{0,.1},.22,.05,1.));
 assert(!transition_start_clear(free,free,{0,.1},.22,-.05,1.));
 assert(!transition_start_clear(free,free,{0,.1},.22,.05,0.));
}

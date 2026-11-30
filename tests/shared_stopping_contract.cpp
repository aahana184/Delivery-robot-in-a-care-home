// Synthetic exact geometry/budget tests; not physical navigation evidence.
#include <cassert>
#include "carehome_navigation/transition_admission.hpp"
using namespace carehome_navigation;
int main(){
 ClearanceGrid g{400,400,.01,-2.,-2.,0.,std::vector<int8_t>(160000,0)};
 for(int y=0;y<400;++y)for(int x=0;x<170;++x)g.data[y*400+x]=100;
 const std::vector<Point> path{{0,0},{.1,0},{1.,0}};
 assert(stopping_start_reason(g,g,{0,0},0,.22,.1,.05,.5,false,{}).empty());
 assert(!stopping_start_reason(g,g,{-.05,0},0,.22,.1,.05,.5,false,{}).empty());
 assert(!stopping_start_reason(g,g,{0,0},0,.22,.1,.05,.08,false,{}).empty());
 auto accepted=connect_stopping_path(g,g,path,{0,0},.22,.1,.2,.5,.05);
 assert(accepted.verdict.reason.empty());
 assert(!connect_stopping_path(g,g,path,{-.05,0},.22,.1,.2,.5,.05).verdict.reason.empty());
 assert(stopping_path_reason(g,g,path,{0,0},.22,.2,.05).empty());
 // Good target/start disks cannot admit an obstacle inside the swept connector.
 auto middle=g;middle.data[200*400+250]=100;
 assert(middle.clear({0,0},.27)&&middle.clear({1.,0},.42));
 assert(!stopping_path_reason(g,middle,path,{0,0},.22,.2,.05).empty());
 // Existing incoming velocity also requires its whole stopping sweep.
 assert(!stopping_start_reason(g,g,{0,0},3.141592653589793,.22,.1,.05,.5,false,{{.1,0}}).empty());
 // Identical map/pose/ledger can become feasible when recent motion stops.
 // A0.31m half-corridor opens just ahead; reserve is reached at0.095m.
 ClearanceGrid corridor{400,400,.01,-2.,-2.,0.,std::vector<int8_t>(160000,0)};
 for(int y=0;y<400;++y)for(int x=0;x<201;++x)if(y<169||y>=231)corridor.data[y*400+x]=100;
 const std::vector<Point> exit{{0,0},{.095,0},{.8,0}};
 assert(stopping_start_reason(corridor,corridor,{0,0},0,.22,.1,.08,.15,false,{}).empty());
 RejectedConnectorMemo memo;
 assert(!connect_stopping_path(corridor,corridor,exit,{0,0},.22,.1,.2,.15,.08,&memo).verdict.reason.empty());
 assert(connect_stopping_path(corridor,corridor,exit,{0,0},.22,.1,.2,.15,.05,&memo).verdict.reason.empty());
}

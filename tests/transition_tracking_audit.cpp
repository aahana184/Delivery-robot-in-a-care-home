// Independent executed-trajectory oracle using production disk/cell geometry.
// Test utility only; never used to authorize robot motion.
#include <deque>
#include "carehome_navigation/path_clearance.hpp"
using namespace carehome_navigation;
static std::deque<ClearanceGrid> grids;
extern "C" int add_grid(int w,int h,double r,double x,double y,double yaw,const int8_t * data){
 grids.push_back({w,h,r,x,y,yaw,std::vector<int8_t>(data,data+w*h)});return grids.size()-1;
}
extern "C" double swept_radius(int id,double ax,double ay,double bx,double by){
 const auto &g=grids.at(id);double low=0.,high=1.;
 for(int i=0;i<27;++i){const double mid=(low+high)/2.;if(g.segment_clear({ax,ay},{bx,by},mid))low=mid;else high=mid;}
 return low;
}

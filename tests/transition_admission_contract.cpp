// Recorded-input admission comparison; never submits navigation or motion.
#include <iomanip>
#include <iostream>
#include "carehome_navigation/transition_admission.hpp"
using namespace carehome_navigation;
ClearanceGrid read_grid(){
 ClearanceGrid g;std::cin>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;
 g.data.resize(g.width*g.height);for(auto &v:g.data){int value;std::cin>>value;v=value;}return g;
}
double radius(const ClearanceGrid &g,Point p){double lo=0,hi=1;for(int i=0;i<45;++i){double mid=(lo+hi)/2;if(g.clear(p,mid))lo=mid;else hi=mid;}return lo;}
int main(){
 auto slam=read_grid(),master=read_grid();Point robot;double remaining;int count;
 std::cin>>robot.x>>robot.y>>remaining>>count;std::vector<Point> path(count);for(auto &p:path)std::cin>>p.x>>p.y;
 if(!std::cin||!slam.valid()||!master.valid()||path.empty())return 2;
 const auto geometric=connect_path_start(slam,master,path,robot,.22,.1,.2,remaining);
 const auto native=connect_stopping_path(slam,master,path,robot,.22,.1,.2,remaining,.05);
 const bool controller=stopping_start_reason(slam,master,robot,0,.22,.1,.05,remaining,false,{}).empty();
 // Diagnostic geometric countercheck ONLY: retain0.32m route/0.42m endpoint,
 // include0.05m stopping displacement and keep the original remaining cap.
 // This is not a simulation of RPP or a proof of physical execution.
 const auto protected_path=connect_path_start(slam,master,path,robot,.27,.05,.15,std::max(0.,remaining-.05));
 std::cout<<std::setprecision(17)<<"{\"slam_clearance_m\":"<<radius(slam,robot)<<",\"master_clearance_m\":"<<radius(master,robot)
  <<",\"endpoint_clear_042\":"<<(slam.clear(path.back(),.42)&&master.clear(path.back(),.42)?"true":"false")
  <<",\"native_preflight_accepted\":"<<(native.verdict.reason.empty()?"true":"false")<<",\"native_reason\":"<<std::quoted(native.verdict.reason)
  <<",\"legacy_geometric_accepted\":"<<(geometric.verdict.reason.empty()?"true":"false")
  <<",\"native_transition_length_m\":"<<native.verdict.transition_length<<",\"controller_start_accepted\":"<<(controller?"true":"false")
  <<",\"protected_connector_accepted\":"<<(protected_path.verdict.reason.empty()?"true":"false")<<",\"protected_reason\":"<<std::quoted(protected_path.verdict.reason)
  <<",\"protected_transition_length_m\":"<<protected_path.verdict.transition_length<<",\"protected_alternatives_checked\":"<<protected_path.alternatives_checked<<"}\n";
}

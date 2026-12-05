// Recorded geometry only: runs the unchanged exploration planning check on given paths.
#include <fstream>
#include <iostream>
#include "carehome_navigation/start_transition.hpp"
using namespace carehome_navigation;
ClearanceGrid read(std::istream& in){ClearanceGrid g;in>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;g.data.resize(g.width*g.height);for(auto&v:g.data){int n;in>>n;v=n;}return g;}
int main(int argc,char**argv){
 if(argc<2){std::cerr<<"usage: look_in_path_check input.txt\n";return 2;}
 std::ifstream in(argv[1]);auto slam=read(in),master=read(in);Point robot;int count;
 in>>robot.x>>robot.y>>count;if(!in||count<1){std::cerr<<"bad input\n";return 2;}
 int failed=0;
 for(int i=0;i<count;++i){
  int n;in>>n;std::vector<Point> path(n);for(auto&p:path)in>>p.x>>p.y;
  if(!in){std::cerr<<"bad path\n";return 2;}
  // The values the custom robot's mission uses: 0.42 m clearance, 0.1 m tracking, 0.2 m stop, 0.5 m transition.
  const auto result=validate_planning_path(slam,master,path,robot,.42,.1,.2,.5);
  std::cout<<"path "<<i<<" to ("<<path.back().x<<","<<path.back().y<<"): "<<(result.reason.empty()?"passes":result.reason)<<"\n";
  if(!result.reason.empty())++failed;
 }
 return failed?1:0;
}

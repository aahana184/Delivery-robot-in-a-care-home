// Exact synthetic/recorded geometry checks, not live navigation evidence.
#include <cassert>
#include <fstream>
#include <iostream>
#include "carehome_navigation/path_connection.hpp"
using namespace carehome_navigation;
ClearanceGrid read(std::istream& in){ClearanceGrid g;in>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;g.data.resize(g.width*g.height);for(auto&v:g.data){int n;in>>n;v=n;}return g;}
int main(int argc,char**argv){
 if(argc>1){std::ifstream in(argv[1]);auto s=read(in),m=read(in);Point robot;double budget;int n;in>>robot.x>>robot.y>>budget>>n;std::vector<Point> path(n);for(auto&p:path)in>>p.x>>p.y;
  auto old=validate_planning_path(s,m,path,robot,.22,.1,.2,budget);assert(!old.reason.empty());auto result=connect_path_start(s,m,path,robot,.22,.1,.2,budget);
  assert(result.verdict.reason.empty()&&result.join_index>=0);assert(result.points.front().x==robot.x&&result.points.front().y==robot.y);assert(result.points.back().x==path.back().x&&result.points.back().y==path.back().y);
  assert(validate_planning_path(s,m,result.points,robot,.22,.1,.2,budget).reason.empty());std::cout<<"recorded connection passed, join "<<result.join_index<<" reserve distance "<<result.verdict.transition_length<<"\n";return 0;
 }
 ClearanceGrid g{100,80,.05,-1.,-2.,0.,std::vector<int8_t>(8000,0)};
 for(int y=0;y<80;++y)for(int x=0;x<11;++x)g.data[y*100+x]=100;
 Point robot{-.15,0};std::vector<Point> bad{{-.16,-.05},{-.16,.05},{.1,.05},{.8,0}};
 assert(!validate_planning_path(g,g,bad,robot,.22,.1,.2,.5).reason.empty());
 auto fixed=connect_path_start(g,g,bad,robot,.22,.1,.2,.5);
 assert(fixed.verdict.reason.empty()&&fixed.join_index==2&&fixed.points.size()==3);
 assert(fixed.points.front().x==robot.x&&fixed.points.front().y==robot.y);
 assert(fixed.points.back().x==bad.back().x&&fixed.points.back().y==bad.back().y);
 Point tracked{-.14,-.01};
 assert(!validate_planning_path(g,g,fixed.points,tracked,.22,.1,.2,.49).reason.empty());
 auto following=validate_tracking_connection(g,g,fixed.points,tracked,.22,.1,.2,.5,.49);
 assert(following.verdict.reason.empty()&&following.deviation<.1&&following.verdict.transition_length<.49);
 assert(!validate_tracking_connection(g,g,fixed.points,{-.1,-.2},.22,.1,.2,.5,.49).verdict.reason.empty());
 assert(!validate_tracking_connection(g,g,fixed.points,tracked,.22,.1,.2,.5,.001).verdict.reason.empty());
 assert(!connect_path_start(g,g,bad,{-.24,0},.22,.1,.2,.5).verdict.reason.empty());
 assert(!connect_path_start(g,g,bad,robot,.22,.1,.2,.01).verdict.reason.empty());
 auto good=connect_path_start(g,g,{{-.15,0},{.1,0},{.8,0}},robot,.22,.1,.2,.5);
 assert(good.verdict.reason.empty()&&good.join_index==-1); // preserve an already valid path
 // Both prefix endpoints are safe; its complete swept disk hits a middle cell.
 auto blocked=g;for(int y=0;y<80;++y)for(int x=11;x<15;++x)blocked.data[y*100+x]=100;
 blocked.data[44*100+25]=100;Point start{.05,0};std::vector<Point> obstructed{{.04,-.05},{.04,.05},{.55,0},{.8,0}};
 assert(blocked.clear(start,.22)&&blocked.clear({.55,0},.32)&&blocked.clear({.8,0},.42));
 auto alternate=connect_path_start(blocked,g,obstructed,start,.22,.1,.2,.5);
 assert(alternate.verdict.reason.empty());
 assert(validate_planning_path(blocked,g,alternate.points,start,.22,.1,.2,.5).reason.empty());
 blocked.data[44*100+25]=-1;
 assert(connect_path_start(g,blocked,obstructed,start,.22,.1,.2,.5).verdict.reason.empty());
 // A complete wall prevents connection to the far endpoint, while the
 // current execution disk and that endpoint are individually safe.
 auto sealed=g;for(int y=0;y<80;++y)sealed.data[y*100+26]=100;
 assert(sealed.clear(start,.22)&&sealed.clear(obstructed.back(),.42));
 assert(!connect_path_start(sealed,g,obstructed,start,.22,.1,.2,.5).verdict.reason.empty());
 auto endpoint=g;endpoint.data[40*100+43]=100;
 assert(!connect_path_start(g,endpoint,bad,robot,.22,.1,.2,.5).verdict.reason.empty());
 // Cache only a native-tested connector negative, not a survey graph root or
 // complete goal failure. A different join must remain available.
 RejectedConnectorMemo memo;memo.observe_grids(1,2);
 assert(!memo.clear(blocked,blocked,start,{.55,0},.22,.32));const auto evaluations=memo.evaluations;
 assert(!memo.clear(blocked,blocked,start,{.55,0},.22,.32));
 assert(memo.hits>0&&memo.evaluations==evaluations);
 auto tail=obstructed;tail.back()={.85,0};
 auto detour=tail;detour.insert(detour.begin()+3,{.1,-.35});detour.insert(detour.end()-1,{.8,-.35});
 assert(connect_path_start(blocked,blocked,detour,start,.22,.1,.2,.5,&memo).verdict.reason.empty());
 auto cleared=g;memo.observe_grids(3,4);
 assert(memo.clear(cleared,cleared,start,{.55,0},.22,.32));
 assert(connect_path_start(cleared,cleared,tail,start,.22,.1,.2,.5,&memo).verdict.reason.empty());
 std::cout<<"certified path construction passed\n";
}

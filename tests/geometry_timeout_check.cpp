// Recorded and synthetic kernel checks, not live navigation evidence.
#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>
#include "carehome_navigation/path_connection.hpp"
using namespace carehome_navigation;
ClearanceGrid read(std::istream& in){ClearanceGrid g;in>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;g.data.resize(g.width*g.height);for(auto&v:g.data){int n;in>>n;v=n;}return g;}
int main(int argc,char**argv){
 if(argc>1){std::ifstream in(argv[1]);auto s=read(in),m=read(in);Point p;double b;int n;in>>p.x>>p.y>>b>>n;std::vector<Point> path(n);for(auto&q:path)in>>q.x>>q.y;
  auto begun=std::chrono::steady_clock::now();auto r=connect_path_start(s,m,path,p,.22,.1,.2,b);
  std::cout<<"seconds="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begun).count()<<" alternatives="<<r.alternatives_checked<<" reason="<<r.verdict.reason<<"\n";
  assert(r.verdict.reason=="remaining path clearance");
  // This recorded case has no viable connector into a safe suffix. Repeating
  // full checks of already-proven unsafe suffixes caused21391 wasted attempts.
  assert(r.alternatives_checked==0);return 0;
 }
 ClearanceGrid g{100,80,.05,-1.,-2.,0.,std::vector<int8_t>(8000,0)};
 for(int y=0;y<80;++y)for(int x=0;x<11;++x)g.data[y*100+x]=100;
 Point robot{-.15,0};std::vector<Point> path{{-.16,-.05},{-.16,.05},{.1,.05},{.8,0}};
 auto good=connect_path_start(g,g,path,robot,.22,.1,.2,.5);assert(good.verdict.reason.empty());
 assert(validate_planning_path(g,g,good.points,robot,.22,.1,.2,.5).reason.empty());
 auto sealed=g;for(int y=0;y<80;++y)sealed.data[y*100+26]=100;
 assert(!connect_path_start(sealed,g,path,robot,.22,.1,.2,.5).verdict.reason.empty());
#ifdef TEST_CANCEL
 auto stopped=connect_path_start(g,g,path,robot,.22,.1,.2,.5,nullptr,[]{return true;});
 assert(stopped.verdict.reason.find("CANDIDATE_TIMEOUT:")==0);
 int fast_polls=0;
 auto expired_fast=connect_path_start(g,g,good.points,robot,.22,.1,.2,.5,nullptr,[&]{return ++fast_polls>1;});
 assert(expired_fast.verdict.reason.find("CANDIDATE_TIMEOUT:")==0);
 int polls=0;auto bounded=connect_path_start(sealed,g,path,robot,.22,.1,.2,.5,nullptr,[&]{return ++polls>3;});
 assert(bounded.verdict.reason.find("CANDIDATE_TIMEOUT:")==0&&polls<=4);
#endif
}

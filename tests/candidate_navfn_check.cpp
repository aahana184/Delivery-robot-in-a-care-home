// OFFLINE recorded-grid check: installed NavFn plugin + production connector.
// No Gazebo, ground truth, pose perturbation, mock action or loaded SLAM state.
#include <fstream>
#include <iomanip>
#include <iostream>
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "carehome_navigation/path_connection.hpp"
#include "rclcpp/rclcpp.hpp"
using namespace carehome_navigation;
ClearanceGrid read_grid(std::istream & in) {
 ClearanceGrid g;in>>g.width>>g.height>>g.resolution>>g.ox>>g.oy>>g.yaw;
 g.data.resize(g.width*g.height);for(auto & v:g.data){int value;in>>value;v=value;}return g;
}
int main(int argc,char ** argv) {
 rclcpp::init(argc,argv);int code=1;
 try {
  if(argc<3)throw std::runtime_error("input and output paths required");
  const double clearance=argc>3?std::stod(argv[3]):.22;
  std::ifstream input(argv[1]);auto slam=read_grid(input),master=read_grid(input);
  std::vector<unsigned char> raw(master.data.size());for(auto & v:raw){int value;input>>value;v=value;}
  Point robot,target;double yaw,budget;input>>robot.x>>robot.y>>target.x>>target.y>>yaw>>budget;
  if(!input)throw std::runtime_error("incomplete recorded fixture");
  auto map=std::make_shared<nav2_costmap_2d::Costmap2DROS>("recorded_costmap");
  map->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
  map->set_parameter(rclcpp::Parameter("global_frame",std::string("map")));
  map->configure();auto grid=map->getCostmap();
  grid->resizeMap(master.width,master.height,master.resolution,master.ox,master.oy);
  std::copy(raw.begin(),raw.end(),grid->getCharMap());
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("recorded_planner");
  node->declare_parameter("GridBased.tolerance",.3);
  node->declare_parameter("GridBased.use_astar",false);
  node->declare_parameter("GridBased.allow_unknown",false);
  auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());nav2_navfn_planner::NavfnPlanner planner;
  planner.configure(node,"GridBased",tf,map);
  geometry_msgs::msg::PoseStamped start,goal;start.header.frame_id=goal.header.frame_id="map";
  start.header.stamp=goal.header.stamp=node->now();start.pose.position.x=robot.x;start.pose.position.y=robot.y;start.pose.orientation.w=1.;
  goal.pose.position.x=target.x;goal.pose.position.y=target.y;goal.pose.orientation.z=std::sin(yaw/2);goal.pose.orientation.w=std::cos(yaw/2);
  auto path=planner.createPlan(start,goal,[]{return false;});std::vector<Point> points;
  for(const auto & pose:path.poses)points.push_back({pose.pose.position.x,pose.pose.position.y});
  const auto result=connect_path_start(slam,master,points,robot,clearance,.1,.2,budget);
  const auto execution=result.points.empty()?"empty path":validate_path(master,result.points,robot,clearance,.2);
  std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"scope\":\"offline installed NavFn on recorded grids; not live navigation\",\"raw_path\":[";
  for(size_t i=0;i<points.size();++i){if(i)out<<",";out<<"["<<points[i].x<<","<<points[i].y<<"]";}
  out<<"],\"constructed_path\":[";
  for(size_t i=0;i<result.points.size();++i){if(i)out<<",";out<<"["<<result.points[i].x<<","<<result.points[i].y<<"]";}
  out<<"],\"reason\":"<<std::quoted(result.verdict.reason)<<",\"execution_reason\":"<<std::quoted(execution)<<",\"join_index\":"<<result.join_index<<",\"transition_m\":"<<result.verdict.transition_length<<",\"remaining_budget_m\":"<<budget<<"}\n";
  code=result.verdict.reason.empty()&&execution.empty()?0:1;planner.cleanup();map->cleanup();
 } catch(const std::exception & e){std::cerr<<e.what()<<"\n";}
 rclcpp::shutdown();return code;
}

// Real FollowPath/controller/safety chain. Controlled recorded-relative path,
// not a NavigateToPose mission, planner output, or synthetic action result.
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>
#include "behaviortree_cpp/bt_factory.h"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "carehome_interfaces/srv/check_exploration_path.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
using namespace std::chrono_literals;
static volatile std::sig_atomic_t stop_requested=0;
static void stop(int){stop_requested=1;}
int main(int argc,char **argv){
 rclcpp::init(argc,argv);if(argc<6)return 2;
 std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
 auto node=std::make_shared<rclcpp::Node>("transition_tracking_probe");
 auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());tf2_ros::TransformListener listener(*tf,node,false);
 // The explicit background executor below services TF and simulation clock
 // together; avoid a second hidden listener node/context during short tests.
 tf->setUsingDedicatedThread(true);
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);std::thread thread([&]{executor.spin();});int result=2;
 try{
  auto follower=rclcpp_action::create_client<nav2_msgs::action::FollowPath>(node,"follow_path");
  if(!follower->wait_for_action_server(8s))throw std::runtime_error("FollowPath discovery failed before BT construction");
  // A just-created sim-time node can jump from0 to the current clock during
  // discovery. TF's ROS-time timeout then expires prematurely. Bound startup
  // by steady wall time without authorizing any motion while TF is missing.
  const auto tf_deadline=std::chrono::steady_clock::now()+5s;
  while(!tf->canTransform("map","base_footprint",tf2::TimePointZero)&&std::chrono::steady_clock::now()<tf_deadline)std::this_thread::sleep_for(20ms);
  if(!tf->canTransform("map","base_footprint",tf2::TimePointZero))throw std::runtime_error("TF precondition unavailable");
  auto cost=node->create_client<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap");
  auto authority=node->create_client<carehome_interfaces::srv::CheckExplorationPath>("/mission/check_exploration_path");
  if(!cost->wait_for_service(5s)||!authority->wait_for_service(5s))throw std::runtime_error("native preflight services not discovered");
  auto snapshot=cost->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  if(snapshot.wait_for(5s)!=std::future_status::ready)throw std::runtime_error("costmap precondition timed out");
  auto req=std::make_shared<carehome_interfaces::srv::CheckExplorationPath::Request>();req->clearance=.22;req->tracking_allowance=.1;req->stop_tolerance=.2;req->transition_limit=.5;
  auto state=authority->async_send_request(req);
  if(state.wait_for(5s)!=std::future_status::ready||!state.get()->valid)throw std::runtime_error("transition authority precondition failed");
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(argv[1]);factory.registerFromPlugin(argv[2]);factory.registerFromPlugin(argv[3]);
  auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
  bb->set("server_timeout",500ms);bb->set("bt_loop_duration",10ms);bb->set("wait_for_service_timeout",1000ms);
  nav_msgs::msg::Path path;path.header.frame_id="map";bb->set("path",path);bb->set("goal",geometry_msgs::msg::PoseStamped());
  std::string controller=argv[5];bool automatic=controller=="auto";
  std::string xml="<root BTCPP_format=\"4\"><BehaviorTree ID=\"MainTree\"><ReactiveSequence><ExplorationPlanClear path=\"{path}\" validated_path=\"{validated_path}\" goal=\"{goal}\" clearance=\"0.22\" tracking_allowance=\"0.1\" stop_tolerance=\"0.2\" transition_max=\"0.5\"";
  if(automatic)xml+=" controller_id=\"{transition_controller}\"";
  xml+="/><ExplorationPathClear path=\"{validated_path}\" goal=\"{goal}\" clearance=\"0.22\" stop_tolerance=\"0.2\"/><FollowPath path=\"{validated_path}\" controller_id=\""+(automatic?"{transition_controller}":controller)+"\" goal_checker_id=\"general_goal_checker\" error_code_id=\"{error}\"/></ReactiveSequence></BehaviorTree></root>";
  auto tree=factory.createTreeFromText(xml,bb);auto deadline=std::chrono::steady_clock::now()+55s;
  // Internal BT clients/subscriptions are instantiated only by tree creation.
  // Match the production navigator's pre-goal discovery phase explicitly.
  std::this_thread::sleep_for(500ms);std::ofstream(std::string(argv[4])+".ready")<<"native services and TF ready\n";
  while(!stop_requested&&!std::ifstream(argv[4]).good()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(20ms);
  std::ifstream input(argv[4]);input>>path.header.stamp.sec>>path.header.stamp.nanosec;double x,y;
  while(input>>x>>y){geometry_msgs::msg::PoseStamped p;p.header=path.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;path.poses.push_back(p);}
  if(path.poses.size()<2)throw std::runtime_error("controlled path not supplied");
  bb->set("path",path);bb->set("goal",path.poses.back());auto status=BT::NodeStatus::RUNNING;
  while(!stop_requested&&rclcpp::ok()&&status==BT::NodeStatus::RUNNING&&std::chrono::steady_clock::now()<deadline){status=tree.tickOnce();std::this_thread::sleep_for(10ms);}
  tree.haltTree();result=status==BT::NodeStatus::SUCCESS?0:status==BT::NodeStatus::FAILURE?1:2;
  std::cout<<"controller_probe_terminal status="<<BT::toStr(status)<<" ros_s="<<node->now().seconds()<<" stop_requested="<<stop_requested<<"\n";
 }catch(const std::exception &e){std::cerr<<e.what()<<"\n";}
 executor.cancel();thread.join();rclcpp::shutdown();return result;
}

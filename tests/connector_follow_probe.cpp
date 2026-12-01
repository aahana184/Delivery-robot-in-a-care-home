// Controlled LIVE test: real NavFn path with an explicitly perturbed start;
// production planning node + unchanged execution guard + real Nav2 FollowPath.
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
#include "behaviortree_cpp/bt_factory.h"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
using namespace std::chrono_literals;
int main(int argc,char **argv)
{
  rclcpp::init(argc,argv);
  if(argc<5) {std::cerr<<"planning-library guard-library follow-library real-navfn-path.txt\n";return 2;}
  auto node=std::make_shared<rclcpp::Node>("controlled_connector_follow");
  auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener listener(*tf);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
  std::thread spin([&] {executor.spin();});
  int result=2;
  try {
    auto readiness=rclcpp_action::create_client<nav2_msgs::action::FollowPath>(node,"follow_path");
    if(!readiness->wait_for_action_server(5s)) {throw std::runtime_error("FollowPath discovery failed");}
    auto costmap=node->create_client<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap");
    if(!costmap->wait_for_service(5s)) {throw std::runtime_error("costmap discovery failed");}
    auto snapshot=costmap->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
    if(snapshot.wait_for(5s)!=std::future_status::ready) {throw std::runtime_error("costmap precondition failed");}
    if(!tf->canTransform("map","base_footprint",tf2::TimePointZero,tf2::durationFromSec(5.))) {
      throw std::runtime_error("TF discovery precondition failed");
    }
    BT::BehaviorTreeFactory factory;factory.registerFromPlugin(argv[1]);factory.registerFromPlugin(argv[2]);factory.registerFromPlugin(argv[3]);
    auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
    bb->set("server_timeout",std::chrono::milliseconds(500));
    bb->set("bt_loop_duration",std::chrono::milliseconds(10));
    bb->set("wait_for_service_timeout",std::chrono::milliseconds(1000));
    nav_msgs::msg::Path path;path.header.frame_id="map";
    bb->set("path",path);bb->set("goal",geometry_msgs::msg::PoseStamped());
    auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><ReactiveSequence>
      <ExplorationPlanClear path="{path}" validated_path="{validated_path}" goal="{goal}" clearance="0.22" tracking_allowance="0.1" stop_tolerance="0.2" transition_max="0.5"/>
      <ExplorationPathClear path="{validated_path}" goal="{goal}" clearance="0.22" stop_tolerance="0.2"/>
      <FollowPath path="{validated_path}" controller_id="FollowPath" goal_checker_id="general_goal_checker" error_code_id="{error}"/>
    </ReactiveSequence></BehaviorTree></root>)",bb);
    auto deadline=std::chrono::steady_clock::now()+60s;
    // Instantiate subscriptions/clients before the parent prepares the goal,
    // matching the production navigator lifecycle. Never tick an empty path.
    // Preparation consumes the SAME total probe budget, not a longer deadline.
    while(rclcpp::ok() && !std::ifstream(argv[4]).good() && std::chrono::steady_clock::now()<deadline) {
      std::this_thread::sleep_for(20ms);
    }
    std::ifstream input(argv[4]);int sec;unsigned nano;input>>sec>>nano;path.header.stamp.sec=sec;path.header.stamp.nanosec=nano;double x,y;
    while(input>>x>>y) {geometry_msgs::msg::PoseStamped p;p.header=path.header;
      p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;path.poses.push_back(p);}
    if(path.poses.size()<2) {throw std::runtime_error("missing real NavFn path");}
    bb->set("path",path);bb->set("goal",path.poses.back());
    auto status=BT::NodeStatus::RUNNING;
    while(rclcpp::ok() && status==BT::NodeStatus::RUNNING && std::chrono::steady_clock::now()<deadline) {
      status=tree.tickOnce();std::this_thread::sleep_for(10ms);
    }
    tree.haltTree();
    result=status==BT::NodeStatus::SUCCESS ? 0 : status==BT::NodeStatus::FAILURE ? 1 : 2;
    std::cout<<"controlled_connector_terminal status="<<BT::toStr(status)<<" ros_s="<<node->now().seconds()<<"\n";
  } catch(const std::exception & e) {std::cerr<<e.what()<<"\n";}
  executor.cancel();spin.join();rclcpp::shutdown();return result;
}

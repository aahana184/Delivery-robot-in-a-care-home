// Synthetic ROS service/BT protocol; no Gazebo or physical navigation claim.
#include <cassert>
#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <thread>
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "carehome_interfaces/srv/check_exploration_path.hpp"
using namespace std::chrono_literals;
int starts=0,halts=0;
class Follower:public BT::StatefulActionNode{
 public:using StatefulActionNode::StatefulActionNode;
 static BT::PortsList providedPorts(){return {};}
 BT::NodeStatus onStart()override{++starts;return BT::NodeStatus::RUNNING;}
 BT::NodeStatus onRunning()override{return BT::NodeStatus::RUNNING;}
 void onHalted()override{++halts;}
};
int main(int argc,char **argv){
 rclcpp::init(argc,argv);assert(argc==2);
 auto node=std::make_shared<rclcpp::Node>("evidence_failure_probe"),server=std::make_shared<rclcpp::Node>("evidence_failure_services");auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
 auto pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
 nav_msgs::msg::OccupancyGrid map;map.header.frame_id="map";map.info.width=map.info.height=80;map.info.resolution=.05;map.info.origin.position.x=map.info.origin.position.y=-2.;map.info.origin.orientation.w=1.;map.data.resize(6400,0);
 auto cost=server->create_service<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap",[&](nav2_msgs::srv::GetCostmap::Request::SharedPtr,nav2_msgs::srv::GetCostmap::Response::SharedPtr out){auto &m=out->map;m.header.frame_id="map";m.header.stamp=server->now();m.metadata.size_x=m.metadata.size_y=80;m.metadata.resolution=.05;m.metadata.origin=map.info.origin;m.data.resize(6400,0);});
 std::atomic<int> mode{0};
 auto authority=server->create_service<carehome_interfaces::srv::CheckExplorationPath>("/mission/check_exploration_path",[&](carehome_interfaces::srv::CheckExplorationPath::Request::SharedPtr,carehome_interfaces::srv::CheckExplorationPath::Response::SharedPtr out){int m=mode;out->epoch=m==2?"restarted":"original";out->valid=out->accepted=m==3;out->reason=m==1?"LEDGER_INVALID: discontinuity":m==3?"":"EVIDENCE_UNAVAILABLE: odometry stamp/receipt/TF coverage not fresh";out->stamp=out->odom_stamp=server->now().seconds();out->remaining=.5;out->stopping_allowance=.05;out->full_reserve=true;out->robot.header.frame_id="map";out->robot.header.stamp=server->now();out->robot.pose.orientation.w=1.;});
 std::mutex mutex;std::vector<std::string>audits;
 auto sub=node->create_subscription<std_msgs::msg::String>("/mission/path_validation",rclcpp::QoS(100).transient_local(),[&](std_msgs::msg::String::ConstSharedPtr m){std::lock_guard<std::mutex>l(mutex);audits.push_back(m->data);});
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);executor.add_node(server);std::thread spin([&]{executor.spin();});std::atomic<bool>running{true};std::thread sensor([&]{while(running){auto msg=map;msg.header.stamp=node->now();pub->publish(msg);geometry_msgs::msg::TransformStamped t;t.header=msg.header;t.child_frame_id="base_footprint";t.transform.rotation.w=1.;tf->setTransform(t,"synthetic",false);std::this_thread::sleep_for(20ms);}});
 BT::BehaviorTreeFactory f;f.registerFromPlugin(argv[1]);f.registerNodeType<Follower>("Follower");auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);nav_msgs::msg::Path path;path.header.frame_id="map";for(double x:{0.,.5,1.}){geometry_msgs::msg::PoseStamped p;p.header.frame_id="map";p.pose.position.x=x;p.pose.orientation.w=1.;path.poses.push_back(p);}bb->set("path",path);bb->set("goal",path.poses.back());
 auto tree=f.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><ReactiveSequence><ExplorationPlanClear path="{path}" validated_path="{validated}" controller_id="{controller}" goal="{goal}" clearance="0.22" stop_tolerance="0.2" tracking_allowance="0.1" transition_max="0.5"/><Follower/></ReactiveSequence></BehaviorTree></root>)",bb);
 bool passed=true;
 auto run=[&](int m,const std::string &expected){mode=m;tree.haltTree();path.poses[1].pose.position.x=.5+m*.01;bb->set("path",path);size_t before;{std::lock_guard<std::mutex>l(mutex);before=audits.size();}auto deadline=std::chrono::steady_clock::now()+2s;bool found=false;while(std::chrono::steady_clock::now()<deadline){tree.tickOnce();std::this_thread::sleep_for(25ms);std::lock_guard<std::mutex>l(mutex);for(size_t i=before;i<audits.size();++i)if(audits[i].find("\"reason\":\""+expected)!=std::string::npos){found=true;break;}if(found)break;}if(!found){std::lock_guard<std::mutex>l(mutex);for(const auto &row:audits)std::cerr<<row<<'\n';}return found;};
 passed&=run(0,"EVIDENCE_UNAVAILABLE:");passed&=starts==0;
 passed&=run(1,"stale, restarted or invalid transition authority");passed&=starts==0;
 passed&=run(2,"stale, restarted or invalid transition authority");passed&=starts==0;
 mode=3;tree.haltTree();auto deadline=std::chrono::steady_clock::now()+2s;while(!starts&&std::chrono::steady_clock::now()<deadline){tree.tickOnce();std::this_thread::sleep_for(20ms);}passed&=starts==1;
 mode=0;std::this_thread::sleep_for(250ms);passed&=tree.tickOnce()==BT::NodeStatus::FAILURE;passed&=halts==1;
 tree.haltTree();running=false;sensor.join();executor.cancel();spin.join();rclcpp::shutdown();return passed?0:1;
}

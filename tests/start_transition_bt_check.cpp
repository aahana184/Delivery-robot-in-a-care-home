// Native BT with synthetic map/odom/service: protocol regression, NOT Gazebo.
#include <cassert>
#include <iostream>
#include <chrono>
#include <mutex>
#include <thread>
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "tf2_ros/buffer.h"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "carehome_interfaces/srv/check_exploration_path.hpp"
using namespace std::chrono_literals;
int starts=0,halts=0;
class Follower:public BT::StatefulActionNode {
public:
 Follower(const std::string & n,const BT::NodeConfig & c):StatefulActionNode(n,c){}
 static BT::PortsList providedPorts(){return {BT::InputPort<nav_msgs::msg::Path>("path")};}
 BT::NodeStatus onStart()override{nav_msgs::msg::Path p;assert(getInput("path",p));assert(p.poses.size()==3);assert(std::abs(p.poses.front().pose.position.x+.15)<1e-9);assert(std::abs(p.poses.front().pose.position.y)<1e-9);++starts;return BT::NodeStatus::RUNNING;}
 BT::NodeStatus onRunning()override{return BT::NodeStatus::RUNNING;}
 void onHalted()override{++halts;}
};
int main(int argc,char **argv){
 rclcpp::init(argc,argv);assert(argc>=3);
 auto node=std::make_shared<rclcpp::Node>("transition_native");
 auto server=std::make_shared<rclcpp::Node>("transition_costmap");
 auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
 auto map_pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
 auto tf_pub=node->create_publisher<tf2_msgs::msg::TFMessage>("/tf",100);
 auto odom_pub=node->create_publisher<nav_msgs::msg::Odometry>("/odom",rclcpp::SensorDataQoS());
 nav_msgs::msg::OccupancyGrid map;map.header.frame_id="map";map.info.width=100;map.info.height=80;
 map.info.resolution=.05;map.info.origin.position.x=-1.;map.info.origin.position.y=-2.;map.info.origin.orientation.w=1.;map.data.resize(8000,0);
 for(int y=0;y<80;++y)for(int x=0;x<11;++x)map.data[y*100+x]=100;
 nav2_msgs::msg::Costmap cost;cost.header=map.header;cost.metadata.size_x=100;cost.metadata.size_y=80;
 cost.metadata.resolution=.05;cost.metadata.origin=map.info.origin;cost.data.resize(8000,0);
 std::mutex mutex;std::atomic<bool> delay{false};std::vector<std::string> audits;
 auto audit_sub=node->create_subscription<std_msgs::msg::String>("/mission/path_validation",rclcpp::QoS(100).transient_local(),[&](std_msgs::msg::String::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex);audits.push_back(m->data);});
 auto service=server->create_service<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap",
 [&](nav2_msgs::srv::GetCostmap::Request::SharedPtr,nav2_msgs::srv::GetCostmap::Response::SharedPtr response){
   if(delay.load())std::this_thread::sleep_for(80ms);
   std::lock_guard<std::mutex> lock(mutex);response->map=cost;response->map.header.stamp=node->now();
 });
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(server);executor.add_node(node);std::thread spin([&]{executor.spin();});
 BT::BehaviorTreeFactory factory;factory.registerFromPlugin(argv[1]);factory.registerFromPlugin(argv[2]);factory.registerNodeType<Follower>("Follower");
 auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
 nav_msgs::msg::Path path;path.header.frame_id="map";
 for(auto xy:std::vector<std::pair<double,double>>{{-.16,-.05},{-.16,.05},{.1,.05},{.8,0}}){geometry_msgs::msg::PoseStamped p;p.header.frame_id="map";p.pose.position.x=xy.first;p.pose.position.y=xy.second;p.pose.orientation.w=1.;path.poses.push_back(p);}
 bb->set("path",path);bb->set("goal",path.poses.back());
 const auto xml=R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><ReactiveSequence><ExplorationPlanClear path="{path}" validated_path="{validated_path}" controller_id="{controller}" goal="{goal}" clearance="0.22" stop_tolerance="0.2" tracking_allowance="0.1" transition_max="0.5"/><ExplorationPathClear path="{validated_path}" goal="{goal}" clearance="0.22" stop_tolerance="0.2"/><Follower path="{validated_path}"/></ReactiveSequence></BehaviorTree></root>)";
 std::atomic<double> odom_x{0.},robot_x{-.15};std::mutex sensor_mutex;
 auto emit=[&](){
  std::lock_guard<std::mutex> sample_lock(sensor_mutex);
  map.header.stamp=node->now();map_pub->publish(map);
  nav_msgs::msg::Odometry o;o.header.stamp=node->now();o.header.frame_id="odom";o.child_frame_id="base_footprint";o.pose.pose.position.x=odom_x.load();odom_pub->publish(o);
  geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";t.child_frame_id="base_footprint";t.header.stamp=o.header.stamp;t.transform.translation.x=robot_x.load();t.transform.rotation.w=1.;tf->setTransform(t,"synthetic",false);tf2_msgs::msg::TFMessage msg;msg.transforms.push_back(t);tf_pub->publish(msg);
 };
 auto publish=[&](double x){robot_x=x;emit();};
 std::atomic<bool> emitting{true};std::thread sensors([&]{while(emitting){emit();std::this_thread::sleep_for(20ms);}});
 auto tree=factory.createTreeFromText(xml,bb);
 {
  auto full_bb=BT::Blackboard::create();full_bb->set("node",node);full_bb->set("tf_buffer",tf);full_bb->set("path",path);full_bb->set("goal",path.poses.back());
  auto full_tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><ExplorationPlanClear path="{path}" validated_path="{validated}" controller_id="{controller}" goal="{goal}" clearance="0.22" stop_tolerance="0.2" tracking_allowance="0.1" transition_max="0.5"/></BehaviorTree></root>)",full_bb);
  auto full_status=BT::NodeStatus::RUNNING;auto full_deadline=std::chrono::steady_clock::now()+2s;
  while(full_status!=BT::NodeStatus::SUCCESS&&std::chrono::steady_clock::now()<full_deadline){publish(-.12);full_status=full_tree.tickOnce();if(full_status==BT::NodeStatus::FAILURE)full_tree.haltTree();std::this_thread::sleep_for(20ms);}
  if(full_status!=BT::NodeStatus::SUCCESS){std::lock_guard<std::mutex> lock(mutex);for(const auto &row:audits)std::cerr<<row<<"\n";}
  assert(full_status==BT::NodeStatus::SUCCESS);assert(full_bb->get<std::string>("controller")=="FollowPath");
  // A30mm map-frame correction can enter the reserve band during this SAME
  // goal. Its normal controller must not receive an escape it cannot certify.
  publish(-.15);std::this_thread::sleep_for(30ms);
  assert(full_tree.tickOnce()==BT::NodeStatus::FAILURE);
  assert(full_bb->get<std::string>("controller")=="FollowPath"); // no live controller swap
  full_tree.haltTree();
 }
 const auto deadline=std::chrono::steady_clock::now()+3s;
 while(starts==0&&std::chrono::steady_clock::now()<deadline){publish(-.15);tree.tickOnce();std::this_thread::sleep_for(20ms);}
 if(starts!=1){std::lock_guard<std::mutex> lock(mutex);for(const auto &v:audits)std::cerr<<v<<"\n";}
 assert(starts==1); // raw quantized connector was rejected; constructed path reached guard/follower
 assert(bb->get<std::string>("controller")=="Transition");
 auto initial=bb->get<nav_msgs::msg::Path>("validated_path");
 for(int i=0;i<3;++i){publish(-.15);tree.tickOnce();std::this_thread::sleep_for(10ms);}
 auto again=bb->get<nav_msgs::msg::Path>("validated_path");
 assert(initial==again); // cached admitted path, no 10 Hz path/action churn
 publish(-.14);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
 assert(initial==bb->get<nav_msgs::msg::Path>("validated_path")); // bounded tracking uses the SAME certified path
 publish(-.15);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
 {std::lock_guard<std::mutex> lock(mutex);assert(std::any_of(audits.begin(),audits.end(),[](const auto&s){return s.find("\"connector_repaired\":true")!=std::string::npos;}));}
 // TF can arrive one sample before its matching odometry: synchronise to
 // the fixed TF sample, without relaxing timestamp coverage or freshness.
 geometry_msgs::msg::TransformStamped newer;newer.header.frame_id="map";newer.child_frame_id="base_footprint";
 newer.header.stamp=node->now();newer.transform.translation.x=-.15;newer.transform.rotation.w=1.;tf->setTransform(newer,"synthetic",false);
 std::thread delayed_odom([&]{std::this_thread::sleep_for(5ms);publish(-.15);});
 auto synchronised=tree.tickOnce();delayed_odom.join();assert(synchronised==BT::NodeStatus::RUNNING);assert(starts==1&&halts==0);
 // Full reserve ends the privilege. Re-entering the band must perform
 // fresh strict admission, rather than reuse a previous episode's tracking latch.
 publish(.1);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
 assert(bb->get<std::string>("controller")=="Transition"); // latch through this goal

 publish(-.14);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
 assert(std::abs(bb->get<nav_msgs::msg::Path>("validated_path").poses.front().pose.position.x+.14)<1e-9);
 publish(-.15);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
 tree.haltTree(); // no BT checks while odometry continues to arrive
 for(int i=1;i<=7;++i){odom_x=i*.05;publish(-.15);std::this_thread::sleep_for(20ms);}
 auto authority=node->create_client<carehome_interfaces::srv::CheckExplorationPath>("/mission/check_exploration_path");
 assert(authority->wait_for_service(1s));
 auto query=[&](double margin,double limit){
  auto req=std::make_shared<carehome_interfaces::srv::CheckExplorationPath::Request>();
  req->clearance=.22;req->tracking_allowance=margin;req->stop_tolerance=.2;req->transition_limit=limit;
  auto f=authority->async_send_request(req);assert(f.wait_for(1s)==std::future_status::ready);return f.get();
 };
 auto normal=query(.1,.5);assert(normal->valid&&std::abs(normal->remaining-.15)<1e-9);
 auto altered=query(0.,.5);assert(!altered->valid); // must not close episode with smaller geometry
 assert(!query(.1,.6)->valid); // authority never adopts a caller's larger bound
 normal=query(.1,.5);assert(normal->valid&&std::abs(normal->remaining-.15)<1e-9);
 // An actual full-path service request after consuming nearly all of the
 // same episode must fail BEFORE any navigation/follower submission.
 odom_x=.495;publish(-.15);std::this_thread::sleep_for(25ms);
 auto over=std::make_shared<carehome_interfaces::srv::CheckExplorationPath::Request>();
 over->clearance=.22;over->tracking_allowance=.1;over->stop_tolerance=.2;over->transition_limit=.5;over->path=path;
 auto rejected=authority->async_send_request(over);assert(rejected.wait_for(1s)==std::future_status::ready);
 auto certificate=rejected.get();assert(certificate->valid&&!certificate->accepted&&certificate->remaining<.006&&certificate->path.poses.empty());
 assert(starts==1); // checking a failed connector cannot submit it to the follower
 for(int i=1;i<=12;++i){odom_x=i*.05;publish(-.15);std::this_thread::sleep_for(5ms);}
 for(int i=11;i>=0;--i){odom_x=i*.05;publish(-.15);std::this_thread::sleep_for(5ms);}
 path.header.stamp=node->now();bb->set("path",path); // no replan/halting budget renewal
 std::this_thread::sleep_for(30ms);
 assert(tree.tickOnce()==BT::NodeStatus::FAILURE);assert(starts==1&&halts==1);
 tree.haltTree();
 // Replacement BT instances share the SAME authoritative exhausted episode.
 auto replacement=factory.createTreeFromText(xml,bb);
 BT::NodeStatus replacement_status=BT::NodeStatus::RUNNING;
 for(int i=0;i<12;++i){publish(-.15);replacement_status=replacement.tickOnce();assert(starts==1);std::this_thread::sleep_for(20ms);}
 assert(replacement_status==BT::NodeStatus::FAILURE);
 assert(starts==1&&halts==1);replacement.haltTree();
 // A late full-reserve estimate cannot retroactively excuse over-budget travel.
 publish(.1);assert(replacement.tickOnce()==BT::NodeStatus::FAILURE);assert(starts==1);
 // Unsafe current pose: no new follower can start.
 auto unsafe=factory.createTreeFromText(xml,bb);const auto until=std::chrono::steady_clock::now()+300ms;
 while(std::chrono::steady_clock::now()<until){publish(-.24);unsafe.tickOnce();std::this_thread::sleep_for(20ms);}
 assert(starts==1);unsafe.haltTree();
 {std::lock_guard<std::mutex> lock(mutex);

  // The earlier admitted tree's budget failure is post-admission; the separate
  // never-admitted unsafe tree above is correctly an initial failure.
  assert(std::any_of(audits.begin(),audits.end(),[](const auto&s){return s.find("\"accepted\":false")!=std::string::npos&&s.find("\"initial_admission\":false")!=std::string::npos;}));
 }
 // Obstructed interior segment with nominally safe start and endpoint.
 map.data[40*100+24]=100;
 {std::lock_guard<std::mutex> lock(mutex);cost.data[40*100+24]=254;}
 auto obstructed=factory.createTreeFromText(xml,bb);const auto end=std::chrono::steady_clock::now()+300ms;
 while(std::chrono::steady_clock::now()<end){publish(-.15);obstructed.tickOnce();std::this_thread::sleep_for(20ms);}
 assert(starts==1);obstructed.haltTree();
 emitting=false;sensors.join();executor.cancel();spin.join();rclcpp::shutdown();
}

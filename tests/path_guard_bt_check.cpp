// Native BT with synthetic grids/TF/service: regression evidence, not Gazebo.
#include <cassert>
#include <atomic>
#include <mutex>
#include <thread>
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "tf2_ros/buffer.h"
using namespace std::chrono_literals;
int starts=0,halts=0,plans=0;
nav_msgs::msg::Path replacement;
class DummyPlan : public BT::SyncActionNode {
public:
  DummyPlan(const std::string & n,const BT::NodeConfig & c):SyncActionNode(n,c) {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<nav_msgs::msg::Path>("path")};}
  BT::NodeStatus tick() override {++plans;setOutput("path",replacement);return BT::NodeStatus::SUCCESS;}
};
class DummyFollow : public BT::StatefulActionNode {
public:
  DummyFollow(const std::string & n,const BT::NodeConfig & c):StatefulActionNode(n,c) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {++starts;return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
  void onHalted() override {++halts;}
};
int main(int argc,char **argv)
{
  rclcpp::init(argc,argv);assert(argc>=4);
  auto node=std::make_shared<rclcpp::Node>("guard_native_test");
  auto server=std::make_shared<rclcpp::Node>("costmap_native_test");
  auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
  nav_msgs::msg::OccupancyGrid map;map.header.frame_id="map";map.header.stamp=node->now();
  map.info.width=map.info.height=80;map.info.resolution=.1;map.info.origin.position.x=-2.;
  map.info.origin.position.y=-2.;map.info.origin.orientation.w=1.;map.data.resize(6400,0);
  nav2_msgs::msg::Costmap cost;cost.header=map.header;cost.metadata.size_x=cost.metadata.size_y=80;
  cost.metadata.resolution=.1;cost.metadata.origin=map.info.origin;cost.data.resize(6400,0);
  std::mutex mutex;
  auto service=server->create_service<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap",
    [&](nav2_msgs::srv::GetCostmap::Request::SharedPtr,nav2_msgs::srv::GetCostmap::Response::SharedPtr res) {
      std::lock_guard<std::mutex> lock(mutex);res->map=cost;res->map.header.stamp=node->now();
    });
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(server);
  std::thread spin([&] {executor.spin();});
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(argv[1]);factory.registerNodeType<DummyFollow>("DummyFollow");
  auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
  nav_msgs::msg::Path path;path.header=map.header;
  for(auto y:{0.,2.}) {geometry_msgs::msg::PoseStamped p;p.header=map.header;p.pose.position.y=y;p.pose.orientation.w=1.;path.poses.push_back(p);}
  bb->set("path",path);bb->set("goal",path.poses.back());
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><ReactiveSequence><ExplorationPathClear path="{path}" goal="{goal}" clearance="0.22" stop_tolerance="0.2"/><DummyFollow/></ReactiveSequence></BehaviorTree></root>)",bb);
  auto robot=[&](double x,double y) {geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";
    t.header.stamp=node->now();t.child_frame_id="base_footprint";t.transform.translation.x=x;
    t.transform.translation.y=y;t.transform.rotation.w=1.;tf->setTransform(t,"synthetic",false);};
  for(int y=10;y<=30;++y) {map.data[y*80+30]=100;} // x1m wall between robot and path
  robot(0,0);pub->publish(map);
  const auto deadline=std::chrono::steady_clock::now()+3s;
  while(starts==0 && std::chrono::steady_clock::now()<deadline) {tree.tickOnce();std::this_thread::sleep_for(10ms);}
  assert(starts==1);
  robot(2,0);assert(tree.tickOnce()==BT::NodeStatus::FAILURE);
  // With unchanged grid/path, a robot-only correction must invalidate connection.
  tree.haltTree();robot(0,0);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);assert(starts==2);
  // No costmap topic is published: current service data must catch changes even
  // when the publisher uses incremental updates and origin/shape do not change.
  {std::lock_guard<std::mutex> lock(mutex);cost.data[40*80+22]=254;}
  std::this_thread::sleep_for(250ms);
  assert(tree.tickOnce()==BT::NodeStatus::FAILURE);assert(starts==2);
  // Nav2 costs are not occupancy probabilities. Applying the clearance disk
  // to inscribed/inflated costs would count the robot footprint twice.
  for(const uint8_t value:{1,100,252,253,254,255}) {
    {std::lock_guard<std::mutex> lock(mutex);cost.data[40*80+22]=value;}
    tree.haltTree();robot(0,0);std::this_thread::sleep_for(250ms);
    const auto before=starts;const auto status=tree.tickOnce();
    assert(status==(value<254 ? BT::NodeStatus::RUNNING:BT::NodeStatus::FAILURE));
    assert(starts==before+(value<254 ? 1:0));
  }
  // Wrong frame and stale data must not reach the controller.
  {std::lock_guard<std::mutex> lock(mutex);cost.data[40*80+22]=0;}
  // Nominally safe route at x0 passes an obstacle whose rectangle starts at
  // x.30. Admit it to the controller with .22, but deny it BEFORE FollowPath
  // when planning reserves another .10. Existing execution guard is unchanged.
  tree.haltTree();robot(0,0);map.header.stamp=node->now();
  // The previous case deliberately cached unknown cost. A newly returned path
  // forces a current service query, rather than assuming that cache expired.
  path.header.stamp=node->now();bb->set("path",path);
  map.data[30*80+23]=100;pub->publish(map);
  std::this_thread::sleep_for(50ms);
  assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
  tree.haltTree();const auto before_planning=starts;
  auto planned=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><Sequence><ExplorationPathClear path="{path}" goal="{goal}" clearance="0.32" stop_tolerance="0.1"/><ReactiveSequence><ExplorationPathClear path="{path}" goal="{goal}" clearance="0.22" stop_tolerance="0.2"/><DummyFollow/></ReactiveSequence></Sequence></BehaviorTree></root>)",bb);
  auto planned_status=planned.tickOnce();const auto plan_deadline=std::chrono::steady_clock::now()+3s;
  while(planned_status==BT::NodeStatus::RUNNING && std::chrono::steady_clock::now()<plan_deadline) {
    std::this_thread::sleep_for(10ms);planned_status=planned.tickOnce();
  }
  assert(planned_status==BT::NodeStatus::FAILURE);assert(starts==before_planning);
  planned.haltTree();map.data[30*80+23]=0;map.header.stamp=node->now();pub->publish(map);
  // Exercise the actual production control-node topology on a replacement
  // plan, while FollowPath is already RUNNING. Synthetic planner/controller
  // stubs count starts and halts; this is not real navigation evidence.
  factory.registerFromPlugin(argv[2]);factory.registerFromPlugin(argv[3]);
  factory.registerNodeType<DummyPlan>("DummyPlan");replacement=path;
  auto pipeline=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree"><PipelineSequence><RateController hz="1.0"><Sequence><DummyPlan path="{path}"/><ExplorationPathClear path="{path}" goal="{goal}" clearance="0.32" stop_tolerance="0.1"/></Sequence></RateController><ReactiveSequence><ExplorationPathClear path="{path}" goal="{goal}" clearance="0.22" stop_tolerance="0.2"/><DummyFollow/></ReactiveSequence></PipelineSequence></BehaviorTree></root>)",bb);
  const auto pipeline_start=starts;const auto pipeline_deadline=std::chrono::steady_clock::now()+3s;
  while(starts==pipeline_start && std::chrono::steady_clock::now()<pipeline_deadline) {
    pipeline.tickOnce();std::this_thread::sleep_for(10ms);
  }
  assert(starts==pipeline_start+1);const auto running_halts=halts;
  map.data[30*80+23]=100;map.header.stamp=node->now();pub->publish(map);
  replacement.header.stamp=node->now();
  for(auto & p:replacement.poses) {p.pose.position.x=.01;}
  std::this_thread::sleep_for(1100ms);
  assert(pipeline.tickOnce()==BT::NodeStatus::FAILURE);
  assert(plans>=2);assert(starts==pipeline_start+1);assert(halts==running_halts+1);
  pipeline.haltTree();bb->set("path",path);
  map.data[30*80+23]=0;map.header.stamp=node->now();pub->publish(map);
  std::this_thread::sleep_for(250ms);tree.haltTree();robot(0,0);
  const auto before=starts;
  assert(tree.tickOnce()==BT::NodeStatus::RUNNING);assert(starts==before+1);
  map.header.stamp=node->now();map.header.frame_id="odom";pub->publish(map);
  std::this_thread::sleep_for(50ms);assert(tree.tickOnce()==BT::NodeStatus::FAILURE);
  tree.haltTree();map.header.frame_id="map";map.header.stamp=node->now();pub->publish(map);
  std::this_thread::sleep_for(50ms);assert(tree.tickOnce()==BT::NodeStatus::RUNNING);
  map.header.stamp=node->now()+rclcpp::Duration::from_seconds(10.);pub->publish(map);
  std::this_thread::sleep_for(50ms);assert(tree.tickOnce()==BT::NodeStatus::FAILURE);
  executor.cancel();spin.join();rclcpp::shutdown();
}

#include <chrono>
#include <iomanip>
#include <sstream>
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "carehome_navigation/path_clearance.hpp"

namespace carehome_navigation
{
class ExplorationPathClear : public BT::StatefulActionNode
{
  struct Snapshot {
    ClearanceGrid grid;double stamp=0.;uint64_t hash=0;
    std::chrono::steady_clock::time_point received;bool seen=false;
  };
public:
  ExplorationPathClear(const std::string & name,const BT::NodeConfig & config)
  : BT::StatefulActionNode(name,config)
  {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;options.callback_group=group_;
    map_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",
      rclcpp::QoS(1).transient_local().reliable(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        receive(slam_,msg->header,msg->info.width,msg->info.height,msg->info.resolution,
          msg->info.origin,msg->data);
      },options);
    costmap_client_=node_->create_client<nav2_msgs::srv::GetCostmap>(
      "/global_costmap/get_costmap",rmw_qos_profile_services_default,group_);
    costmap_audit_=node_->create_publisher<nav2_msgs::msg::Costmap>(
      "/mission/path_validation_costmap",rclcpp::QoS(10).transient_local().reliable());
    audit_=node_->create_publisher<std_msgs::msg::String>("/mission/path_validation",
      rclcpp::QoS(100).transient_local().reliable());
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("clearance"),BT::InputPort<double>("stop_tolerance")};
  }
  BT::NodeStatus onStart() override {started_=std::chrono::steady_clock::now();return check();}
  BT::NodeStatus onRunning() override {return check();}
  void onHalted() override {}
private:
  static double seconds(const builtin_interfaces::msg::Time & t) {return t.sec+t.nanosec*1e-9;}
  void receive(Snapshot & snapshot,const std_msgs::msg::Header & header,int w,int h,double r,
    const geometry_msgs::msg::Pose & origin,const std::vector<int8_t> & data)
  {
    if(snapshot.seen && seconds(header.stamp)<snapshot.stamp) {return;}
    const auto & q=origin.orientation;
    const bool planar=std::abs(q.x)+std::abs(q.y)<1e-5 &&
      std::abs(q.w*q.w+q.z*q.z-1.)<1e-3;
    snapshot.grid={w,h,r,origin.position.x,origin.position.y,
      2.*std::atan2(q.z,q.w),data};
    if(header.frame_id!="map" || !planar) {snapshot.grid.data.clear();}
    snapshot.stamp=seconds(header.stamp);snapshot.received=std::chrono::steady_clock::now();
    snapshot.seen=true;snapshot.hash=1469598103934665603ULL;
    auto mix=[&](uint64_t v) {snapshot.hash^=v;snapshot.hash*=1099511628211ULL;};
    for(auto v:data) {mix(static_cast<uint8_t>(v));}
    for(double v:{r,origin.position.x,origin.position.y,snapshot.grid.yaw}) {
      mix(std::hash<double>{}(v));
    }
    mix(w);mix(h);
  }
  bool fresh(const Snapshot & s,double now) const
  {
    return s.seen && s.grid.valid() && s.stamp>0 && now-s.stamp>=-.5 && now-s.stamp<=5. &&
      std::chrono::duration<double>(std::chrono::steady_clock::now()-s.received).count()<=5.;
  }
  BT::NodeStatus check()
  {
    executor_.spin_some();
    nav_msgs::msg::Path path;geometry_msgs::msg::PoseStamped goal;
    double clearance=0.,tolerance=0.;std::string reason;
    if(!getInput("path",path) || !getInput("goal",goal) ||
      !getInput("clearance",clearance) || !getInput("stop_tolerance",tolerance) ||
      !std::isfinite(clearance) || clearance<=0 || !std::isfinite(tolerance) || tolerance<0 ||
      path.header.frame_id!="map" || goal.header.frame_id!="map" || path.poses.empty()) {
      reason="invalid path/frame/clearance";
    }
    auto now=node_->now().seconds();
    if(reason.empty() && !slam_.seen &&
      std::chrono::steady_clock::now()-started_<std::chrono::seconds(3)) {
      return BT::NodeStatus::RUNNING; // no controller goal while subscriptions initialise
    }
    // Query a complete master snapshot after every newly returned plan, and
    // after 200 ms between completed queries while executing (each service
    // wait is bounded at 100 ms). A costmap_raw-only subscription misses
    // incremental updates, and its last publication can predate the plan.
    const auto path_version=std::to_string(path.header.stamp.sec)+":"+
      std::to_string(path.header.stamp.nanosec);
    if(reason.empty() && (path_version!=queried_path_ ||
      std::chrono::steady_clock::now()-queried_at_>=std::chrono::milliseconds(200))) {
      if(!costmap_client_->service_is_ready()) {reason="costmap service unavailable";}
      else {
        auto future=costmap_client_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
        if(executor_.spin_until_future_complete(future,std::chrono::milliseconds(100))!=
          rclcpp::FutureReturnCode::SUCCESS) {
          costmap_client_->remove_pending_request(future);reason="costmap snapshot timeout";
        } else {
          const auto response=future.get();const auto & msg=response->map;
          std::vector<int8_t> data;data.reserve(msg.data.size());
          // Inscribed/inflated costs already include robot size. Use only
          // lethal cells as obstacle geometry, without double inflation.
          for(auto v:msg.data) {data.push_back(v==255 ? -1 : v==254 ? 100 : 0);}
          const auto old_hash=global_.hash;
          receive(global_,msg.header,msg.metadata.size_x,msg.metadata.size_y,
            msg.metadata.resolution,msg.metadata.origin,data);
          if(global_.hash!=old_hash) {
            published_costmap_stamp_=seconds(msg.header.stamp);costmap_audit_->publish(msg);
          }
          queried_path_=path_version;queried_at_=std::chrono::steady_clock::now();
        }
      }
    }
    now=node_->now().seconds();
    if(reason.empty() && (!fresh(slam_,now) || !fresh(global_,now))) {reason="stale or invalid grid";}
    Point robot{0.,0.};double tf_stamp=0.;
    if(reason.empty()) {
      try {
        const auto transform=tf_->lookupTransform("map","base_footprint",tf2::TimePointZero);
        tf_stamp=seconds(transform.header.stamp);
        robot={transform.transform.translation.x,transform.transform.translation.y};
        if(!std::isfinite(robot.x) || !std::isfinite(robot.y) ||
          now-tf_stamp<-.5 || now-tf_stamp>5.) {reason="stale or invalid TF";}
      } catch(const tf2::TransformException &) {reason="TF unavailable";}
    }
    std::vector<Point> points;uint64_t path_hash=0;
    for(const auto & pose:path.poses) {
      if((!pose.header.frame_id.empty() && pose.header.frame_id!="map") ||
        !std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y)) {
        reason="invalid path pose/frame";break;
      }
      points.push_back({pose.pose.position.x,pose.pose.position.y});
      path_hash^=std::hash<double>{}(pose.pose.position.x)+0x9e3779b9+(path_hash<<6)+(path_hash>>2);
      path_hash^=std::hash<double>{}(pose.pose.position.y)+0x9e3779b9+(path_hash<<6)+(path_hash>>2);
    }
    const auto key=std::to_string(path_hash)+":"+std::to_string(slam_.hash)+":"+
      std::to_string(global_.hash)+":"+std::to_string(clearance)+":"+std::to_string(tolerance);
    if(reason.empty() && (!slam_.grid.clear(robot,clearance) || !global_.grid.clear(robot,clearance))) {
      reason="current footprint clearance";
    }
    // This depends on current robot pose, including TF corrections. Never
    // reuse a prior connection/remaining-path verdict for a different pose.
    if(reason.empty()) {reason=validate_path(slam_.grid,points,robot,clearance,tolerance);}
    if(reason.empty()) {reason=validate_path(global_.grid,points,robot,clearance,tolerance);}
    const auto audit_key=key+":"+reason;
    if(audit_key!=last_audit_) {
      last_audit_=audit_key;std::ostringstream s;s<<std::setprecision(17);
      s<<"{\"sequence\":"<<++sequence_<<",\"stamp\":"<<now<<",\"accepted\":"
       <<(reason.empty()?"true":"false")<<",\"reason\":"<<std::quoted(reason)
       <<",\"map_stamp\":"<<slam_.stamp<<",\"costmap_stamp\":"<<global_.stamp
       <<",\"costmap_data_stamp\":"<<published_costmap_stamp_
       <<",\"tf_stamp\":"<<tf_stamp<<",\"path_stamp\":"<<seconds(path.header.stamp)
       <<",\"map_hash\":\""<<slam_.hash<<"\",\"costmap_hash\":\""<<global_.hash
       <<"\",\"path_poses\":"<<points.size()<<",\"clearance\":"<<clearance
       <<",\"stop_tolerance\":"<<tolerance;
      if(std::isfinite(goal.pose.position.x) && std::isfinite(goal.pose.position.y)) {
        s<<",\"requested_goal\":["<<goal.pose.position.x<<","<<goal.pose.position.y
         <<"],\"goal_stamp\":"<<seconds(goal.header.stamp);
      }
      s<<",\"robot\":["<<robot.x<<","<<robot.y<<"]";
      if(!points.empty()) {s<<",\"endpoint\":["<<points.back().x<<","<<points.back().y<<"]";}
      s<<"}";std_msgs::msg::String message;message.data=s.str();audit_->publish(message);
    }
    return reason.empty()?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  }
  rclcpp::Node::SharedPtr node_;std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr costmap_client_;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr costmap_audit_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr audit_;
  Snapshot slam_,global_;std::chrono::steady_clock::time_point started_;
  std::string queried_path_,last_audit_;std::chrono::steady_clock::time_point queried_at_;
  uint64_t sequence_=0;
  double published_costmap_stamp_=0.;
};
}
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<carehome_navigation::ExplorationPathClear>("ExplorationPathClear");
}

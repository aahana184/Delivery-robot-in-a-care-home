#include <chrono>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <thread>
#include <condition_variable>
#include "carehome_interfaces/srv/check_exploration_path.hpp"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "carehome_navigation/transition_admission.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace carehome_navigation
{
class ExplorationPlanClear : public BT::StatefulActionNode
{
  struct Snapshot {
    ClearanceGrid grid;double stamp=0.;uint64_t hash=0;
    std::chrono::steady_clock::time_point received;bool seen=false;
  };
public:
  ExplorationPlanClear(const std::string & name,const BT::NodeConfig & config)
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
    budget_client_=node_->create_client<carehome_interfaces::srv::CheckExplorationPath>(
      "/mission/check_exploration_path",rclcpp::ServicesQoS(),group_);
    costmap_client_=node_->create_client<nav2_msgs::srv::GetCostmap>(
      "/global_costmap/get_costmap",rclcpp::ServicesQoS(),group_);
    costmap_audit_=node_->create_publisher<nav2_msgs::msg::Costmap>(
      "/mission/path_validation_costmap",rclcpp::QoS(10).transient_local().reliable());
    validated_pub_=node_->create_publisher<nav_msgs::msg::Path>(
      "/mission/validated_path",rclcpp::QoS(10).transient_local().reliable());
    audit_=node_->create_publisher<std_msgs::msg::String>("/mission/path_validation",
      rclcpp::QoS(100).transient_local().reliable());

  }


  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),BT::OutputPort<nav_msgs::msg::Path>("validated_path"),
      BT::OutputPort<std::string>("controller_id"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("clearance"),BT::InputPort<double>("stop_tolerance"),
      BT::InputPort<double>("tracking_allowance"),BT::InputPort<double>("transition_max")};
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
    double clearance=0.,tolerance=0.,margin=0.,limit=0.;std::string reason;PlanningCheck verdict;double traveled=0.;bool memo_hit=false,new_connection=false,tracking_connection=false;double tracking_deviation=0.;
    if(!getInput("path",path) || !getInput("goal",goal) ||
      !getInput("clearance",clearance) || !getInput("stop_tolerance",tolerance) ||
      !getInput("tracking_allowance",margin) || !getInput("transition_max",limit) ||
      !std::isfinite(margin) || margin<0 || !std::isfinite(limit) || limit<=0 ||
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
    carehome_interfaces::srv::CheckExplorationPath::Response state;
    if(reason.empty()) {
      if(!budget_client_->service_is_ready())reason="transition authority unavailable";
      else {
        auto request=std::make_shared<carehome_interfaces::srv::CheckExplorationPath::Request>();
        request->clearance=clearance;request->tracking_allowance=margin;
        request->stop_tolerance=tolerance;request->transition_limit=limit;
        auto future=budget_client_->async_send_request(request);
        if(executor_.spin_until_future_complete(future,std::chrono::milliseconds(250))!=rclcpp::FutureReturnCode::SUCCESS){
          budget_client_->remove_pending_request(future);reason="transition authority timeout";
        } else {
          state=*future.get();now=node_->now().seconds();
          if(authority_epoch_.empty())authority_epoch_=state.epoch;
          if(state.epoch!=authority_epoch_||state.epoch.empty())
            reason="stale, restarted or invalid transition authority";
          else if(!state.valid&&state.reason.rfind("EVIDENCE_UNAVAILABLE:",0)==0)
            reason=state.reason; // stop safely, without claiming endpoint infeasibility
          else if(!state.valid||
             now-state.stamp<-.1||now-state.stamp>.1||now-state.odom_stamp<-.1||now-state.odom_stamp>.1)
            reason="stale, restarted or invalid transition authority";
          else {robot={state.robot.pose.position.x,state.robot.pose.position.y};tf_stamp=seconds(state.robot.header.stamp);}
          if(reason.empty()&&!state.accepted)reason=state.reason;
        }
      }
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
    if(reason.empty()) {
      const bool full=slam_.grid.clear(robot,clearance+margin)&&global_.grid.clear(robot,clearance+margin);
      traveled=state.traveled;
      const double remaining=state.remaining;
      const bool transition_goal=!full||controller_for_goal_=="Transition";
      const double planning_budget=transition_goal?std::max(0.,remaining-state.stopping_allowance):remaining;
      if(transition_goal)reason=stopping_start_reason(slam_.grid,global_.grid,robot,2.*std::atan2(state.robot.pose.orientation.z,state.robot.pose.orientation.w),clearance,margin,state.stopping_allowance,remaining,state.full_reserve,{});
      const bool same_plan=prepared_version_==path_version&&prepared_hash_==path_hash;
      execution_path_=same_plan?prepared_path_:path;
      auto as_points=[](const nav_msgs::msg::Path & p){std::vector<Point> out;for(const auto & v:p.poses)out.push_back({v.pose.position.x,v.pose.position.y});return out;};
      auto actual=as_points(execution_path_);
      verdict=validate_planning_path(slam_.grid,global_.grid,actual,robot,clearance,margin,tolerance,planning_budget);
      if(!reason.empty())verdict.reason=reason;
      if(reason.empty()&&!verdict.reason.empty() && same_plan && prepared_join_>=0 && prepared_admitted_ &&
         prepared_episode_==state.episode && !full) {
        const auto tracking=validate_tracking_connection(slam_.grid,global_.grid,actual,robot,clearance,margin,tolerance,prepared_budget_,planning_budget);
        if(tracking.verdict.reason.empty()){verdict=tracking.verdict;tracking_connection=true;tracking_deviation=tracking.deviation;}
      }
      if(reason.empty()&&!verdict.reason.empty()) {
        // Memoise unchanged rejected plans, excluding their publication stamp.
        // A new goal stamp is not new geometry/evidence. Never send the failed
        // raw path to the controller while trying another frontier.
        const auto memo_key=key+":"+std::to_string(std::hash<double>{}(margin))+":"+std::to_string(std::hash<double>{}(clearance))+":"+std::to_string(std::hash<double>{}(tolerance))+":"+std::to_string(std::hash<double>{}(robot.x))+":"+
          std::to_string(std::hash<double>{}(robot.y))+":"+std::to_string(std::hash<double>{}(remaining))+":"+std::to_string(std::hash<double>{}(state.stopping_allowance))+":"+std::to_string(transition_goal);
        memo_hit=memo_key==connection_key_;
        if(!memo_hit){negative_connectors_.observe_grids(slam_.hash,global_.hash);connection_=transition_goal ? connect_stopping_path(slam_.grid,global_.grid,points,robot,clearance,margin,tolerance,remaining,state.stopping_allowance,&negative_connectors_) : connect_path_start(slam_.grid,global_.grid,points,robot,clearance,margin,tolerance,remaining,&negative_connectors_);connection_key_=memo_key;}
        verdict=connection_.verdict;
        if(verdict.reason.empty()) {
          execution_path_=path;
          if(connection_.join_index>=0) {
            execution_path_.header.stamp=node_->now();execution_path_.poses.clear();
            for(size_t i=0;i<connection_.points.size();++i) {
              auto pose=path.poses.back();pose.header=execution_path_.header;
              pose.pose.position.x=connection_.points[i].x;pose.pose.position.y=connection_.points[i].y;pose.pose.position.z=0.;
              if(i+1<connection_.points.size()) {
                const double yaw=std::atan2(connection_.points[i+1].y-connection_.points[i].y,connection_.points[i+1].x-connection_.points[i].x);
                pose.pose.orientation.x=pose.pose.orientation.y=0.;pose.pose.orientation.z=std::sin(yaw/2);pose.pose.orientation.w=std::cos(yaw/2);
              }
              execution_path_.poses.push_back(pose);
            }
          }
          prepared_join_=connection_.join_index;prepared_reason_=connection_.original_reason;
          prepared_path_=execution_path_;prepared_version_=path_version;prepared_hash_=path_hash;prepared_budget_=remaining;prepared_episode_=state.episode;prepared_admitted_=false;new_connection=prepared_join_>=0;
        }
      } else if(reason.empty()&&!same_plan) {
        prepared_path_=execution_path_;prepared_version_=path_version;prepared_hash_=path_hash;prepared_join_=-1;prepared_admitted_=false;prepared_reason_.clear();
        prepared_budget_=remaining;prepared_episode_=state.episode;
      }
      reason=verdict.reason;
      if(reason.empty()&&transition_goal)reason=stopping_path_reason(slam_.grid,global_.grid,as_points(execution_path_),robot,clearance,tolerance,state.stopping_allowance,margin,remaining,prepared_budget_);
      if(traveled>limit)reason="start transition odometry budget exhausted";
    }
    const auto goal_version=std::to_string(goal.header.stamp.sec)+":"+std::to_string(goal.header.stamp.nanosec);
    const bool initial_admission=goal_version!=admitted_goal_version_;
    const bool reserve_safe=slam_.grid.clear(robot,clearance+margin)&&global_.grid.clear(robot,clearance+margin);
    // FollowPath's active controller cannot be swapped by merely updating its
    // path. Halt this goal first; the owner must await its terminal result and
    // admit a new Transition goal against the SAME distance ledger.
    if(reason.empty()&&!initial_admission&&controller_for_goal_=="FollowPath"&&!reserve_safe)
      reason="reserve lost: new transition-controller goal required";
    if(reason.empty()) {
      if(initial_admission)controller_for_goal_=reserve_safe?"FollowPath":"Transition";
      admitted_goal_version_=goal_version;
      prepared_admitted_=true;
      setOutput("validated_path",execution_path_);
      setOutput("controller_id",controller_for_goal_);
      if(execution_path_!=published_path_){validated_pub_->publish(execution_path_);published_path_=execution_path_;}
    }
    const auto audit_key=key+":"+std::to_string(execution_path_.header.stamp.sec)+":"+std::to_string(execution_path_.header.stamp.nanosec)+":"+std::to_string(memo_hit)+":"+std::to_string(tracking_connection)+":"+std::to_string(int(tracking_deviation*1000))+":"+reason+":"+std::to_string(verdict.transition)+":"+std::to_string(int(traveled*100));
    if(audit_key!=last_audit_) {
      last_audit_=audit_key;std::ostringstream s;s<<std::setprecision(17);
      s<<"{\"sequence\":"<<++sequence_<<",\"stamp\":"<<now<<",\"accepted\":"
       <<(reason.empty()?"true":"false")<<",\"reason\":"<<std::quoted(reason)
       <<",\"map_stamp\":"<<slam_.stamp<<",\"costmap_stamp\":"<<global_.stamp
       <<",\"costmap_data_stamp\":"<<published_costmap_stamp_
       <<",\"tf_stamp\":"<<tf_stamp<<",\"path_stamp\":"<<seconds(execution_path_.header.stamp)
       <<",\"map_hash\":\""<<slam_.hash<<"\",\"costmap_hash\":\""<<global_.hash
       <<"\",\"raw_path_stamp\":"<<seconds(path.header.stamp)
       <<",\"connector_repaired\":"<<(reason.empty()&&prepared_join_>=0?"true":"false")
       <<",\"connector_new\":"<<(new_connection?"true":"false")
       <<",\"connector_join_index\":"<<prepared_join_
       <<",\"connector_original_reason\":"<<std::quoted(prepared_reason_)
       <<",\"tracking_connection\":"<<(tracking_connection?"true":"false")
       <<",\"tracking_deviation\":"<<tracking_deviation
       <<",\"connector_cache_hit\":"<<(memo_hit?"true":"false")
       <<",\"initial_admission\":"<<(initial_admission?"true":"false")
       <<",\"negative_connector_cache_hits\":"<<negative_connectors_.hits
       <<",\"raw_path_poses\":"<<points.size()
       <<",\"path_poses\":"<<execution_path_.poses.size()<<",\"clearance\":"<<(clearance+margin)
       <<",\"stop_tolerance\":"<<std::max(0.,tolerance-margin)
       <<",\"role\":\"planning\",\"execution_clearance\":"<<clearance
       <<",\"transition\":"<<(verdict.transition?"true":"false")
       <<",\"transition_length\":"<<verdict.transition_length
       <<",\"odom_stamp\":"<<state.odom_stamp
       <<",\"stopping_allowance\":"<<state.stopping_allowance<<",\"transition_travel\":"<<traveled<<",\"transition_limit\":"<<limit;
      if(std::isfinite(goal.pose.position.x) && std::isfinite(goal.pose.position.y)) {
        s<<",\"controller_id\":"<<std::quoted(controller_for_goal_)<<",\"requested_goal\":["<<goal.pose.position.x<<","<<goal.pose.position.y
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
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr validated_pub_;
  nav_msgs::msg::Path execution_path_,prepared_path_,published_path_;
  std::string prepared_version_,prepared_reason_,connection_key_;uint64_t prepared_hash_=0;
  RejectedConnectorMemo negative_connectors_;std::string admitted_goal_version_,controller_for_goal_;
  int prepared_join_=-1;ConnectedPath connection_;double prepared_budget_=0.;
  uint64_t episode_serial_=0,prepared_episode_=0;bool prepared_admitted_=false;
  rclcpp::Client<carehome_interfaces::srv::CheckExplorationPath>::SharedPtr budget_client_;
  std::string authority_epoch_;
  Snapshot slam_,global_;std::chrono::steady_clock::time_point started_;
  std::string queried_path_,last_audit_;std::chrono::steady_clock::time_point queried_at_;
  uint64_t sequence_=0;
  double published_costmap_stamp_=0.;
};
}
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<carehome_navigation::ExplorationPlanClear>("ExplorationPlanClear");
}

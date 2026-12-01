// Transition-only real RPP profile, with command/stopping-sweep admission.
// Normal delivery's FollowPath plugin and the independent BT guard are intact.
#include <chrono>
#include <iomanip>
#include <mutex>
#include <sstream>
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "carehome_navigation/transition_admission.hpp"
#include "carehome_interfaces/srv/check_exploration_path.hpp"
using namespace std::chrono_literals;
namespace carehome_navigation {
class TransitionController : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController {
 using RPP=nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
public:
 void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
  RPP::configure(parent,name,tf,costmap);auto node=parent.lock();
  for(const auto &item:std::vector<std::pair<std::string,double>>{{"command_horizon_s",2.},{"stationary_hold_s",.2},{"tracking_allowance_m",.1},{"stop_tolerance_m",.2},{"start_transition_max_m",.5},{"clearance_m",.22}}){
   if(!node->has_parameter(name+"."+item.first))node->declare_parameter(name+"."+item.first,item.second);
  }
  node->get_parameter(name+".command_horizon_s",horizon_);node->get_parameter(name+".stationary_hold_s",hold_);node->get_parameter(name+".tracking_allowance_m",margin_);
  node->get_parameter(name+".stop_tolerance_m",stopping_);node->get_parameter(name+".start_transition_max_m",limit_);
  // Execution disc radius about base_footprint: at least the robot's turning circle.
  // Must equal the authority's and the mission's clearance_m (the launch files pass one value).
  node->get_parameter(name+".clearance_m",clearance_);
  if(!std::isfinite(clearance_)||clearance_<=0)throw std::runtime_error("invalid transition clearance");
  if(!std::isfinite(horizon_)||horizon_!=2.||!std::isfinite(hold_)||hold_<.2||!std::isfinite(margin_)||margin_<0)
   throw std::runtime_error("invalid transition stopping/settling bounds");
  if(!std::isfinite(stopping_)||stopping_<0||!std::isfinite(limit_)||limit_<=0||params_->lookahead_dist<=stopping_)
   throw std::runtime_error("transition lookahead must exceed goal tolerance; invalid transition geometry");
  if(params_->desired_linear_vel!=transition_speed_mps||horizon_!=transition_lease_s+transition_stop_s)
   throw std::runtime_error("Transition profile differs from shared stopping contract");
  maps_=node->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local(),
   [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);map_=*m;map_received_=std::chrono::steady_clock::now();});
  odom_=node->create_subscription<nav_msgs::msg::Odometry>("/odom",rclcpp::QoS(20).best_effort(),
   [this](nav_msgs::msg::Odometry::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);odometry_=*m;odom_received_=std::chrono::steady_clock::now();});
  output_=node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",rclcpp::QoS(10),
   [this](geometry_msgs::msg::Twist::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);output_command_=*m;output_stamp_=node_.lock()->now().seconds();});
  master_=node->create_client<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap");
  authority_=node->create_client<carehome_interfaces::srv::CheckExplorationPath>("/mission/check_exploration_path");
  audit_=node->create_publisher<std_msgs::msg::String>("/transition_controller/events",rclcpp::QoS(100).transient_local());
  grids_=node->create_publisher<nav2_msgs::msg::Costmap>("/transition_controller/costmap",rclcpp::QoS(10).transient_local());
 }
 void activate() override {RPP::activate();audit_->on_activate();grids_->on_activate();}
 void deactivate() override {audit_->on_deactivate();grids_->on_deactivate();RPP::deactivate();}
 void cleanup() override {maps_.reset();odom_.reset();output_.reset();master_.reset();authority_.reset();audit_.reset();grids_.reset();RPP::cleanup();}
 void reset() override {RPP::reset();settled_=false;stationary_since_={};}
 void setPlan(const nav_msgs::msg::Path &path) override {
  certified_path_.clear();for(const auto &p:path.poses)certified_path_.push_back({p.pose.position.x,p.pose.position.y});
  if(!path.poses.empty()){
   const auto &p=path.poses.back().pose.position;
   if(!target_seen_||p.x!=target_.x||p.y!=target_.y){settled_=false;stationary_since_={};target_={p.x,p.y};target_seen_=true;}
  }
  RPP::setPlan(path);
 }
 geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
  const geometry_msgs::msg::Twist &velocity,nav2_core::GoalChecker *checker) override {
  const auto node=node_.lock();const auto began=std::chrono::steady_clock::now();
  if(!master_->service_is_ready())throw nav2_core::NoValidControl("transition master unavailable");
  auto future=master_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  if(future.wait_for(80ms)!=std::future_status::ready){master_->remove_pending_request(future);throw nav2_core::NoValidControl("transition master timeout");}
  const auto response=future.get();const auto &cost=response->map;
  if(!authority_->service_is_ready())throw nav2_core::NoValidControl("transition authority unavailable");
  auto request=std::make_shared<carehome_interfaces::srv::CheckExplorationPath::Request>();request->clearance=clearance_;request->tracking_allowance=margin_;request->stop_tolerance=stopping_;request->transition_limit=limit_;
  auto state_future=authority_->async_send_request(request);
  if(state_future.wait_for(80ms)!=std::future_status::ready){authority_->remove_pending_request(state_future);throw nav2_core::NoValidControl("transition authority timeout");}
  const auto state=state_future.get();if(epoch_.empty())epoch_=state->epoch;
  const double state_now=node->now().seconds();
  if(!state->valid||state->epoch.empty()||state->epoch!=epoch_||!std::isfinite(state->remaining)||state->remaining<0||state->remaining>limit_||!std::isfinite(state->stamp)||!std::isfinite(state->odom_stamp)||state_now-state->stamp>.1||state_now-state->stamp<-.1||state_now-state->odom_stamp>.1||state_now-state->odom_stamp<-.1)
   throw nav2_core::NoValidControl("stale, restarted or invalid transition authority");
  nav_msgs::msg::OccupancyGrid map;nav_msgs::msg::Odometry odometry;geometry_msgs::msg::Twist output;double output_stamp;
  std::chrono::steady_clock::time_point map_received,odom_received;
  {std::lock_guard<std::mutex> lock(mutex_);map=map_;odometry=odometry_;output=output_command_;output_stamp=output_stamp_;map_received=map_received_;odom_received=odom_received_;}
  const double now=node->now().seconds();auto stamp=[](const auto&t){return t.sec+t.nanosec*1e-9;};
  auto fresh=[&](double t,double age){return t>0&&now-t>=-.1&&now-t<=age;};
  if(map.header.frame_id!="map"||cost.header.frame_id!="map"||!fresh(stamp(map.header.stamp),5.)||
   !fresh(stamp(cost.header.stamp),.2)||!fresh(stamp(odometry.header.stamp),.1)||
   std::chrono::duration<double>(began-map_received).count()>5.||std::chrono::duration<double>(began-odom_received).count()>.1)
   throw nav2_core::NoValidControl("stale transition map/odometry");
  if(odometry.header.frame_id!="odom"||odometry.child_frame_id!="base_footprint")throw nav2_core::NoValidControl("invalid transition odometry frame");
  auto make=[](int w,int h,double r,const geometry_msgs::msg::Pose &o,const std::vector<int8_t>&data){
   if(std::abs(o.orientation.x)+std::abs(o.orientation.y)>1e-5||std::abs(o.orientation.z*o.orientation.z+o.orientation.w*o.orientation.w-1.)>1e-3)return ClearanceGrid{};
   return ClearanceGrid{w,h,r,o.position.x,o.position.y,2.*std::atan2(o.orientation.z,o.orientation.w),data};};
  const auto slam=make(map.info.width,map.info.height,map.info.resolution,map.info.origin,map.data);
  std::vector<int8_t> occupied;occupied.reserve(cost.data.size());for(auto c:cost.data)occupied.push_back(c==255?-1:c==254?100:0);
  const auto global=make(cost.metadata.size_x,cost.metadata.size_y,cost.metadata.resolution,cost.metadata.origin,occupied);
  if(!slam.valid()||!global.valid())throw nav2_core::NoValidControl("invalid transition grids");
  geometry_msgs::msg::TransformStamped tr;
  try{tr=tf_->lookupTransform("map","base_footprint",tf2::TimePointZero);}catch(const tf2::TransformException&){throw nav2_core::NoValidControl("transition TF unavailable");}
  if(!fresh(stamp(tr.header.stamp),.2))throw nav2_core::NoValidControl("stale transition TF");
  const Point robot{tr.transform.translation.x,tr.transform.translation.y};const auto &q=tr.transform.rotation;
  const double yaw=2.*std::atan2(q.z,q.w);const bool band=!(slam.clear(robot,clearance_+margin_)&&global.clear(robot,clearance_+margin_));
  geometry_msgs::msg::TwistStamped command;command.header=pose.header;std::string reason=state->accepted?"":state->reason;
  // The existing smoother can retain a command for1s. Validate that lease's
  // entire arc, expanded by a direction-independent1s stopping displacement.
  // This covers braking curvature changes rather than assuming an identical
  // constant-twist brake. The live tests must independently verify this bound.
  const std::vector<StoppingMotion> motions{{velocity.linear.x,velocity.angular.z},{odometry.twist.twist.linear.x,odometry.twist.twist.angular.z},{output.linear.x,output.angular.z}};
  const double stop_budget=transition_stop_s,lease=transition_lease_s;
  const double stop_allowance=std::max(state->stopping_allowance,stopping_allowance(motions)),speed_bound=stop_allowance/stop_budget;
  const double command_remaining=std::max(0.,state->remaining-stop_allowance);
  if(reason.empty())reason=stopping_start_reason(slam,global,robot,yaw,clearance_,margin_,stop_allowance,state->remaining,state->full_reserve,motions);
  if(reason.empty())reason=stopping_path_reason(slam,global,certified_path_,robot,clearance_,stopping_,stop_allowance,margin_,state->remaining,limit_);
  // The previous command, raw odometry and the controller's filtered velocity
  // each require a complete protective stopping sweep, not a point clearance.
  if(now-output_stamp>1.&&(std::abs(output.linear.x)>.002||std::abs(output.angular.z)>.002))reason="stale nonzero safety output";
  const bool stationary=std::abs(odometry.twist.twist.linear.x)<=.002&&std::abs(velocity.linear.x)<=.002&&std::abs(output.linear.x)<=.002;
  if(reason.empty()&&!settled_){
   if(!stationary)stationary_since_={};
   else if(stationary_since_==std::chrono::steady_clock::time_point{})stationary_since_=began;
   else if(std::chrono::duration<double>(began-stationary_since_).count()>=hold_)settled_=true;
  }
  if(reason.empty()&&settled_){
   // The stationary hold emits zero commands first; require their observed
   // safety-chain output before any nonzero controller proposal is considered.
   if(!fresh(output_stamp,.2))reason="transition safety output not fresh";
  }
  if(reason.empty()&&settled_){
   command=RPP::computeVelocityCommands(pose,velocity,checker);
   if(command.twist.linear.x<0||std::abs(command.twist.linear.y)>1e-9||command.twist.linear.x>speed_bound+1e-9)reason="unsupported transition command";
   // The nominal prefix retains its independent nondecreasing-clearance
   // certificate. Tracking may use available clearance only when the WHOLE
   // generated command/stopping sweep remains above the execution requirement.
   else {const auto check=command_sweep(slam,global,robot,yaw,command.twist.linear.x,command.twist.angular.z,lease,clearance_+stop_allowance,std::max(0.,margin_-stop_allowance),false,command_remaining,!state->full_reserve);if(!check.safe)reason=check.reason;}
  }
  uint64_t hash=1469598103934665603ULL;for(auto v:cost.data){hash^=v;hash*=1099511628211ULL;}
  for(double v:{cost.metadata.origin.position.x,cost.metadata.origin.position.y}){hash^=std::hash<double>{}(v);hash*=1099511628211ULL;}
  if(hash!=cost_hash_){grids_->publish(cost);cost_hash_=hash;}
  std::ostringstream s;s<<std::setprecision(17)<<"{\"stamp\":"<<now<<",\"sequence\":"<<++sequence_<<",\"accepted\":"<<(reason.empty()?"true":"false")<<",\"reason\":"<<std::quoted(reason)<<",\"controller_id\":"<<std::quoted(plugin_name_)<<",\"remaining\":"<<state->remaining<<",\"authority_full_reserve\":"<<(state->full_reserve?"true":"false")<<",\"traveled\":"<<state->traveled<<",\"episode\":"<<state->episode<<",\"settled\":"<<(settled_?"true":"false")<<",\"band\":"<<(band?"true":"false")<<",\"robot\":["<<robot.x<<","<<robot.y<<","<<yaw<<"],\"proposed\":["<<command.twist.linear.x<<","<<command.twist.angular.z<<"],\"raw_velocity\":["<<odometry.twist.twist.linear.x<<","<<odometry.twist.twist.angular.z<<"],\"safety_output\":["<<output.linear.x<<","<<output.angular.z<<"],\"horizon_s\":"<<horizon_<<",\"stop_allowance_m\":"<<stop_allowance<<",\"command_lease_s\":"<<lease<<",\"stop_budget_s\":"<<stop_budget<<",\"map_stamp\":"<<stamp(map.header.stamp)<<",\"costmap_stamp\":"<<stamp(cost.header.stamp)<<",\"tf_stamp\":"<<stamp(tr.header.stamp)<<",\"compute_elapsed_s\":"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()<<"}";
  std_msgs::msg::String msg;msg.data=s.str();audit_->publish(msg);
  if(!reason.empty())throw nav2_core::NoValidControl(reason);
  return command;
 }
private:
 std::mutex mutex_;nav_msgs::msg::OccupancyGrid map_;nav_msgs::msg::Odometry odometry_;geometry_msgs::msg::Twist output_command_;double output_stamp_=0.,horizon_=2.,hold_=.2,margin_=.1,clearance_=.22;bool settled_=false,target_seen_=false;Point target_{};
 std::vector<Point> certified_path_;
 uint64_t sequence_=0,cost_hash_=0;std::chrono::steady_clock::time_point map_received_,odom_received_,stationary_since_;
 rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr maps_;rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr output_;
 rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr master_;
 rclcpp::Client<carehome_interfaces::srv::CheckExplorationPath>::SharedPtr authority_;std::string epoch_;double stopping_=.2,limit_=.5;
 rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr audit_;rclcpp_lifecycle::LifecyclePublisher<nav2_msgs::msg::Costmap>::SharedPtr grids_;
};
}
PLUGINLIB_EXPORT_CLASS(carehome_navigation::TransitionController,nav2_core::Controller)

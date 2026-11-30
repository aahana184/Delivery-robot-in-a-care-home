// Persistent authority for the bounded below-reserve episode. No motion output.
#include <condition_variable>
#include <mutex>
#include <random>
#include <sstream>
#include <iomanip>
#include <thread>
#include <functional>
#include "tf2_msgs/msg/tf_message.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "rclcpp/rclcpp.hpp"
#include "carehome_interfaces/srv/check_exploration_path.hpp"
#include "carehome_navigation/path_connection.hpp"
#include "carehome_navigation/transition_odometry.hpp"
#include "carehome_navigation/transition_admission.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
using namespace std::chrono_literals;
namespace carehome_navigation {
struct AuditOnExit {std::function<void()> emit;~AuditOnExit(){try{emit();}catch(const std::exception &){}}};
class ExplorationPathCheck:public rclcpp::Node {
 using Check=carehome_interfaces::srv::CheckExplorationPath;
 static double seconds(const builtin_interfaces::msg::Time &t){return t.sec+t.nanosec*1e-9;}
public:
 ExplorationPathCheck():Node("exploration_path_check"),tf_(get_clock()),listener_(tf_) {
  clearance_=declare_parameter("clearance_m",.22);
  margin_=declare_parameter("tracking_allowance_m",.1);
  stopping_=declare_parameter("goal_position_tolerance_m",.2);
  limit_=declare_parameter("start_transition_max_m",.5);
  if(!std::isfinite(clearance_)||clearance_<=0||!std::isfinite(margin_)||margin_<0||
     !std::isfinite(stopping_)||stopping_<0||!std::isfinite(limit_)||limit_<=0)
    throw std::invalid_argument("invalid authoritative transition configuration");
  budget_.limit=limit_;
  epoch_=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+":"+std::to_string(std::random_device{}());
  data_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  data_executor_.add_callback_group(data_group_,get_node_base_interface());
  rclcpp::SubscriptionOptions options;options.callback_group=data_group_;
  map_sub_=create_subscription<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local(),
   [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);map_=*m;map_received_=std::chrono::steady_clock::now();},options);
  odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/odom",rclcpp::QoS(100).best_effort(),
   [this](nav_msgs::msg::Odometry::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);
    if(m->header.frame_id!="odom"||m->child_frame_id!="base_footprint")odom_.invalidate();
    else odom_.update(int64_t(m->header.stamp.sec)*1000000000+m->header.stamp.nanosec,{m->pose.pose.position.x,m->pose.pose.position.y});
    const double t=seconds(m->header.stamp);motion_={m->twist.twist.linear.x,m->twist.twist.angular.z};
    motion_history_.push_back({t,motion_});while(!motion_history_.empty()&&t-motion_history_.front().first>transition_lease_s)motion_history_.pop_front();
    odom_received_=std::chrono::steady_clock::now();changed_.notify_all();},options);
  output_sub_=create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",rclcpp::QoS(10),
   [this](geometry_msgs::msg::Twist::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);output_={m->linear.x,m->angular.z};output_stamp_=now().seconds();},options);
  tf_receipts_=create_subscription<tf2_msgs::msg::TFMessage>("/tf",rclcpp::QoS(100),
   [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);
    for(const auto &t:m->transforms){Receipt *r=nullptr;
     if(t.header.frame_id=="map"&&t.child_frame_id=="odom")r=&map_tf_receipt_;
     if(t.header.frame_id=="odom"&&t.child_frame_id=="base_footprint")r=&odom_tf_receipt_;
     if(r)*r={seconds(t.header.stamp),std::chrono::steady_clock::now(),true};}},options);
  scans_=create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS(),
   [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m){std::lock_guard<std::mutex> lock(mutex_);
    scan_receipt_={seconds(m->header.stamp),std::chrono::steady_clock::now(),true};},options);
  service_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  query_executor_.add_callback_group(service_group_,get_node_base_interface());
  cost_=create_client<nav2_msgs::srv::GetCostmap>("/global_costmap/get_costmap",rclcpp::ServicesQoS(),service_group_);
  service_=create_service<Check>("/mission/check_exploration_path",[this](const Check::Request::SharedPtr req,Check::Response::SharedPtr out){check(*req,*out);});
  audit_=create_publisher<std_msgs::msg::String>("/mission/transition_state",rclcpp::QoS(100).transient_local());
  grids_=create_publisher<nav2_msgs::msg::Costmap>("/mission/preflight_costmap",rclcpp::QoS(10).transient_local());
  maps_=create_publisher<nav_msgs::msg::OccupancyGrid>("/mission/preflight_map",rclcpp::QoS(10).transient_local());
  paths_=create_publisher<nav_msgs::msg::Path>("/mission/preflight_path",rclcpp::QoS(10).transient_local());
  thread_=std::thread([this]{data_executor_.spin();});
 }
 ~ExplorationPathCheck(){data_executor_.cancel();if(thread_.joinable())thread_.join();}
private:
 void check(const Check::Request &req,Check::Response &out) {
  nav_msgs::msg::OccupancyGrid map;nav2_msgs::msg::Costmap master;
  geometry_msgs::msg::TransformStamped transform;TransitionOdometry odom;
  std::chrono::steady_clock::time_point map_received,odom_received,master_received;
  const auto begun=std::chrono::steady_clock::now();
  auto decision_wall=begun;bool have_decision=false;
  Receipt map_tf,odom_tf,scan;bool have_master=false,have_transform=false,have_map=false;
  std::string stage="parameters";
  const auto ledger_before=budget_;
  Point robot{};
  AuditOnExit final_audit{[&]{
   const auto emitted=std::chrono::steady_clock::now();
   const auto wall=have_decision?decision_wall:emitted;
   auto age=[&](auto time,bool seen){return seen?std::chrono::duration<double>(wall-time).count():-1.;};
   if(!have_decision){std::lock_guard<std::mutex> lock(mutex_);map_tf=map_tf_receipt_;odom_tf=odom_tf_receipt_;scan=scan_receipt_;}
   if(have_master)grids_->publish(master);
   if(!out.valid&&have_map)maps_->publish(map);
   auto number=[](double v){if(!std::isfinite(v))return std::string("null");std::ostringstream n;n<<std::setprecision(17)<<v;return n.str();};
   std::ostringstream a;a<<std::setprecision(17)<<"{\"stamp\":"<<out.stamp<<",\"epoch\":"<<std::quoted(epoch_)
    <<",\"episode\":"<<out.episode<<",\"valid\":"<<(out.valid?"true":"false")<<",\"accepted\":"<<(out.accepted?"true":"false")
    <<",\"remaining\":"<<out.remaining<<",\"stopping_allowance\":"<<out.stopping_allowance<<",\"traveled\":"<<out.traveled<<",\"odom_stamp\":"<<out.odom_stamp
    <<",\"map_stamp\":"<<seconds(map.header.stamp)<<",\"costmap_stamp\":"<<seconds(master.header.stamp)<<",\"tf_stamp\":"<<seconds(transform.header.stamp)
    <<",\"costmap_data_stamp\":"<<seconds(master.metadata.update_time)<<",\"raw_path_stamp\":"<<seconds(req.path.header.stamp)
    <<",\"robot\":["<<robot.x<<","<<robot.y<<"],\"path_poses\":"<<req.path.poses.size()<<",\"transition_length\":"<<out.transition_length<<",\"reason\":"<<std::quoted(out.reason)
    <<",\"stage\":"<<std::quoted(stage)<<",\"clock_type\":"<<int(get_clock()->get_clock_type())<<",\"use_sim_time\":"<<(get_parameter("use_sim_time").as_bool()?"true":"false")
    <<",\"audit_ros_s\":"<<now().seconds()<<",\"query_wall_s\":"<<std::chrono::duration<double>(emitted-begun).count()
    <<",\"map_frame\":"<<std::quoted(map.header.frame_id)<<",\"costmap_frame\":"<<std::quoted(master.header.frame_id)
    <<",\"tf_parent\":"<<std::quoted(transform.header.frame_id)<<",\"tf_child\":"<<std::quoted(transform.child_frame_id)
    <<",\"map_received_age_s\":"<<age(map_received,have_map)<<",\"costmap_response_age_s\":"<<age(master_received,have_master)
    <<",\"sample_odom_stamp\":"<<odom.stamp*1e-9<<",\"tf_available\":"<<(have_transform?"true":"false")
    <<",\"odom_received_age_s\":"<<age(odom_received,odom.seen)<<",\"map_tf_observer_stamp\":"<<map_tf.stamp<<",\"map_tf_observer_received_age_s\":"<<age(map_tf.received,map_tf.seen)
    <<",\"odom_tf_observer_stamp\":"<<odom_tf.stamp<<",\"odom_tf_observer_received_age_s\":"<<age(odom_tf.received,odom_tf.seen)
    <<",\"scan_stamp\":"<<scan.stamp<<",\"scan_received_age_s\":"<<age(scan.received,scan.seen)
    <<",\"limits\":{\"map_s\":5,\"master_s\":0.2,\"tf_s\":0.2,\"odom_s\":0.1,\"future_s\":0.1,\"costmap_query_wall_s\":0.1}"
    <<",\"ledger_before\":{\"active\":"<<(ledger_before.active?"true":"false")<<",\"start_distance\":"<<ledger_before.start<<",\"limit\":"<<ledger_before.limit<<",\"generation\":"<<ledger_before.generation<<",\"serial\":"<<ledger_before.serial<<"}"
    <<",\"ledger_after\":{\"active\":"<<(budget_.active?"true":"false")<<",\"start_distance\":"<<budget_.start<<",\"limit\":"<<budget_.limit<<",\"generation\":"<<budget_.generation<<",\"serial\":"<<budget_.serial<<"}"
    <<",\"odometry_generation\":"<<odom.generation<<",\"odometry_valid\":"<<(odom.valid?"true":"false")<<",\"odometry_distance\":"<<odom.distance
    <<",\"requested_clearance\":"<<number(req.clearance)<<",\"requested_tracking_allowance\":"<<number(req.tracking_allowance)<<",\"requested_transition_limit\":"<<number(req.transition_limit)<<"}";
   std_msgs::msg::String m;m.data=a.str();audit_->publish(m);
  }};
  out.epoch=epoch_;out.stamp=now().seconds();out.reason="invalid preflight parameters";
  if(!std::isfinite(req.clearance)||req.clearance<=0||!std::isfinite(req.tracking_allowance)||req.tracking_allowance<0||!std::isfinite(req.stop_tolerance)||req.stop_tolerance<0||!std::isfinite(req.transition_limit)||req.transition_limit<=0)return;
  if(req.clearance!=clearance_||req.tracking_allowance!=margin_||req.stop_tolerance!=stopping_||req.transition_limit!=limit_){out.reason="request differs from authoritative transition configuration";return;}
  stage="costmap_query";
  if(!cost_->service_is_ready()){out.reason="EVIDENCE_UNAVAILABLE: preflight costmap unavailable";return;}
  auto future=cost_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  if(query_executor_.spin_until_future_complete(future,100ms)!=rclcpp::FutureReturnCode::SUCCESS){cost_->remove_pending_request(future);out.reason="EVIDENCE_UNAVAILABLE: preflight costmap timeout";return;}
  const auto response=future.get();master=response->map;have_master=true;master_received=std::chrono::steady_clock::now();stage="tf_lookup";
  try{transform=tf_.lookupTransform("map","base_footprint",tf2::TimePointZero);have_transform=true;}catch(const tf2::TransformException &){out.reason="EVIDENCE_UNAVAILABLE: preflight TF unavailable";return;}

  {std::unique_lock<std::mutex> lock(mutex_);
   changed_.wait_for(lock,20ms,[&]{return odom_.stamp*1e-9+1e-7>=seconds(transform.header.stamp);});
   map=map_;odom=odom_;map_received=map_received_;odom_received=odom_received_;have_map=map.info.width>0;
   map_tf=map_tf_receipt_;odom_tf=odom_tf_receipt_;scan=scan_receipt_;}
  out.stamp=now().seconds();const auto wall=std::chrono::steady_clock::now();decision_wall=wall;have_decision=true;
  stage="evidence_freshness";
  auto fresh=[&](double stamp,double max){return stamp>0&&out.stamp-stamp>=-.1&&out.stamp-stamp<=max;};
  auto planar=[](const geometry_msgs::msg::Quaternion &q){return std::abs(q.x)+std::abs(q.y)<1e-5&&std::abs(q.z*q.z+q.w*q.w-1.)<1e-3;};
  if(map.header.frame_id!="map"||master.header.frame_id!="map"||!planar(map.info.origin.orientation)||!planar(master.metadata.origin.orientation)){out.reason="EVIDENCE_UNAVAILABLE: invalid grid frame/origin";return;}
  if(!fresh(seconds(map.header.stamp),5.)||std::chrono::duration<double>(wall-map_received).count()>5.){out.reason="EVIDENCE_UNAVAILABLE: SLAM map stamp/receipt not fresh";return;}
  if(!fresh(seconds(master.header.stamp),.2)){out.reason="EVIDENCE_UNAVAILABLE: master stamp not fresh (0.2 s)";return;}
  if(!fresh(seconds(transform.header.stamp),.2)){out.reason="EVIDENCE_UNAVAILABLE: TF stamp not fresh (0.2 s)";return;}
  auto make=[](int w,int h,double r,const geometry_msgs::msg::Pose &o,const std::vector<int8_t>&data){return ClearanceGrid{w,h,r,o.position.x,o.position.y,2.*std::atan2(o.orientation.z,o.orientation.w),data};};
  auto slam=make(map.info.width,map.info.height,map.info.resolution,map.info.origin,map.data);
  std::vector<int8_t> data;for(auto v:master.data)data.push_back(v==255?-1:v==254?100:0);
  auto global=make(master.metadata.size_x,master.metadata.size_y,master.metadata.resolution,master.metadata.origin,data);
  if(!slam.valid()||!global.valid()){out.reason="EVIDENCE_UNAVAILABLE: invalid preflight grids";return;}
  robot={transform.transform.translation.x,transform.transform.translation.y};
  if(!std::isfinite(robot.x)||!std::isfinite(robot.y)){out.reason="EVIDENCE_UNAVAILABLE: invalid preflight pose";return;}
  out.robot.header=transform.header;out.robot.pose.position.x=robot.x;out.robot.pose.position.y=robot.y;out.robot.pose.orientation=transform.transform.rotation;
  const bool usable=odom.seen&&odom.valid&&fresh(odom.stamp*1e-9,.1)&&std::chrono::duration<double>(wall-odom_received).count()<=.1;
  const bool covered=odom.stamp*1e-9+1e-7>=seconds(transform.header.stamp);
  const double reserve=req.clearance+req.tracking_allowance;
  const bool full=slam.clear(robot,reserve)&&global.clear(robot,reserve);
  // Missing timing/coverage cannot corrupt or renew the distance ledger.
  // A discontinuity DURING an episode remains fatal even after fresh samples.
  if(budget_.active&&(budget_.generation!=odom.generation||odom.distance-budget_.start>budget_.limit)){
   stage="ledger";out.reason="LEDGER_INVALID: episode odometry discontinuity or distance exhausted";return;
  }
  if(!usable||!covered){stage="evidence_freshness";out.reason="EVIDENCE_UNAVAILABLE: odometry stamp/receipt/TF coverage not fresh";return;}
  stage="ledger";
  auto state=budget_.observe(odom,full,covered,usable,req.transition_limit);
  out.episode=state.episode;out.traveled=state.traveled;out.remaining=state.remaining;out.odom_stamp=odom.stamp*1e-9;out.full_reserve=state.full_reserve;out.valid=state.valid;
  out.reason=state.valid?"":"LEDGER_INVALID: invalid or exhausted authoritative transition odometry";
  std::vector<StoppingMotion> observed,incoming;double output_stamp;
  {std::lock_guard<std::mutex> lock(mutex_);incoming={motion_,output_};observed=incoming;output_stamp=output_stamp_;
   for(const auto &sample:motion_history_)if(out.stamp-sample.first<=transition_lease_s)observed.push_back(sample.second);}
  out.stopping_allowance=stopping_allowance(observed);
  if(!std::isfinite(out.stopping_allowance)){out.stopping_allowance=0.;out.valid=false;out.reason="BLOCKED_START: invalid motion evidence";}
  if(state.valid)stage="geometry";
  if(state.valid&&!full){
   const auto &q=transform.transform.rotation;
   out.reason=stopping_start_reason(slam,global,robot,2.*std::atan2(q.z,q.w),req.clearance,req.tracking_allowance,out.stopping_allowance,state.remaining,state.full_reserve,incoming);
   if(out.reason.empty()&&out.stamp-output_stamp>transition_lease_s&&(std::abs(incoming.back().v)>.002||std::abs(incoming.back().w)>.002))out.reason="BLOCKED_START: stale nonzero safety output";
  }
  if(state.valid&&out.reason.empty()&&!req.path.poses.empty()){
   std::vector<Point> points;
   if(req.path.header.frame_id!="map"){out.reason="invalid preflight path frame";out.valid=false;}
   for(const auto &p:req.path.poses){if((!p.header.frame_id.empty()&&p.header.frame_id!="map")||!std::isfinite(p.pose.position.x)||!std::isfinite(p.pose.position.y)){out.valid=false;out.reason="invalid preflight pose/frame";break;}points.push_back({p.pose.position.x,p.pose.position.y});}
   if(out.valid){
    // Match the existing client bound; yielding never grants a certificate.
    const auto stop=[&]{return std::chrono::steady_clock::now()-begun>=5s;};
    const auto result=full ? connect_path_start(slam,global,points,robot,req.clearance,req.tracking_allowance,req.stop_tolerance,state.remaining,nullptr,stop) : connect_stopping_path(slam,global,points,robot,req.clearance,req.tracking_allowance,req.stop_tolerance,state.remaining,out.stopping_allowance,nullptr,stop);
    out.reason=result.verdict.reason;out.transition_length=result.verdict.transition_length;
    if(out.reason.empty()){
     out.path=req.path;out.path.header.stamp=now();out.path.poses.clear();
     for(size_t i=0;i<result.points.size();++i){auto pose=req.path.poses.back();pose.header=out.path.header;pose.pose.position.x=result.points[i].x;pose.pose.position.y=result.points[i].y;
      if(i+1<result.points.size()){const double yaw=std::atan2(result.points[i+1].y-result.points[i].y,result.points[i+1].x-result.points[i].x);pose.pose.orientation.x=pose.pose.orientation.y=0.;pose.pose.orientation.z=std::sin(yaw/2);pose.pose.orientation.w=std::cos(yaw/2);}out.path.poses.push_back(pose);}
     paths_->publish(out.path);
    }
   }
  }
  out.accepted=out.valid&&out.reason.empty();

 }
 struct Receipt {double stamp=0.;std::chrono::steady_clock::time_point received{};bool seen=false;};
 Receipt map_tf_receipt_,odom_tf_receipt_,scan_receipt_;
 rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_receipts_;
 rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scans_;
 rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr maps_;
 double clearance_,margin_,stopping_,limit_;
 std::string epoch_;TransitionBudget budget_;TransitionOdometry odom_;nav_msgs::msg::OccupancyGrid map_;
 tf2_ros::Buffer tf_;tf2_ros::TransformListener listener_;
 std::mutex mutex_;std::condition_variable changed_;std::thread thread_;
 std::chrono::steady_clock::time_point map_received_,odom_received_;
 rclcpp::CallbackGroup::SharedPtr data_group_,service_group_;rclcpp::executors::SingleThreadedExecutor data_executor_,query_executor_;
 rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
 rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr output_sub_;
 StoppingMotion motion_,output_;double output_stamp_=0.;std::deque<std::pair<double,StoppingMotion>> motion_history_;
 rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr cost_;rclcpp::Service<Check>::SharedPtr service_;
 rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr grids_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr audit_;rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr paths_;
};
}
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<carehome_navigation::ExplorationPathCheck>());rclcpp::shutdown();}

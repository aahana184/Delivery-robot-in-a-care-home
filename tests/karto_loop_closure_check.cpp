// Recorded sensor diagnosis. No sensor/map publication or navigation commands.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "slam_toolbox/slam_mapper.hpp"
#include "karto_sdk/Mapper.h"

struct LoopTrace : karto::MapperLoopClosureListener {
  double stamp = 0;
  unsigned int closures = 0;
  void LoopClosureCheck(const std::string & text) override {
    std::cout << "LOOP_CHECK " << stamp << " " << std::quoted(text) << std::endl;
  }
  void BeginLoopClosure(const std::string & text) override {
    ++closures; std::cout << "LOOP_BEGIN " << stamp << " " << std::quoted(text) << std::endl;
  }
  void EndLoopClosure(const std::string & text) override {
    std::cout << "LOOP_END " << stamp << " " << std::quoted(text) << std::endl;
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() != 3 && args.size() != 4) {return 2;}
  const bool wrapper_filtered = args.size() == 4 && args[3] == "wrapper-filtered";
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("slam_toolbox");
  node->declare_parameter("debug_logging", false);
  const double interval = node->declare_parameter("minimum_time_interval", 0.2);
  const bool precise = node->declare_parameter("check_min_dist_and_heading_precisely", false);
  pluginlib::ClassLoader<karto::ScanSolver> loader("slam_toolbox", "karto::ScanSolver");
  auto solver = loader.createSharedInstance("solver_plugins::CeresSolver");
  solver->Configure(node);
  std::vector<std::unique_ptr<karto::LocalizedRangeScan>> scans;
  std::ifstream input(args[1]);std::ofstream output(args[2]);
  std::ofstream accepted(args[2]+".accepted-inputs.txt");
  double angle_min, angle_max, increment, range_min, range_max, ox, oy, oyaw;
  unsigned int size;
  input >> angle_min >> angle_max >> increment >> range_min >> range_max >> ox >> oy >> oyaw >> size;
  accepted<<std::setprecision(17)<<angle_min<<' '<<angle_max<<' '<<increment<<' '<<range_min<<' '<<range_max<<' '<<ox<<' '<<oy<<' '<<oyaw<<' '<<size<<'\n';
  std::string line;std::getline(input,line);
  auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("Custom Described Lidar"));
  laser->SetMinimumRange(range_min);laser->SetMaximumRange(range_max);
  laser->SetRangeThreshold(3.5);laser->SetMinimumAngle(angle_min);
  laser->SetMaximumAngle(angle_max);laser->SetAngularResolution(increment);
  laser->SetOffsetPose(karto::Pose2(ox,oy,oyaw));
  const float angular_range=std::fabs(angle_max-angle_min);
  bool full = std::fabs(angular_range-2*M_PI) < (increment-std::numeric_limits<float>::epsilon()*2*M_PI);
  if (angular_range>6.10865 && std::round(angular_range/increment)+1==size) {full=false;}
  laser->SetIs360Laser(full);
  karto::SensorManager::GetInstance()->RegisterSensor(laser);
  LoopTrace listener;
  mapper_utils::SMapper wrapper;wrapper.configure(node);
  auto * mapper=wrapper.getMapper();mapper->SetScanSolver(solver.get());mapper->AddListener(&listener);
  const double distance=mapper->getParamMinimumTravelDistance();
  const double heading=mapper->getParamMinimumTravelHeadingInRadians();
  karto::Pose2 last;double last_stamp=0;unsigned int counter=0;
  output << "stamp,odom_x,odom_y,odom_yaw,map_x,map_y,map_yaw,tf_x,tf_y,tf_yaw,closures,pred_x,pred_y,pred_yaw,current_correction_m,max_history_change_m\n" << std::setprecision(17);
  while(std::getline(input,line)) {
    std::istringstream row(line);double stamp,x,y,theta;row>>stamp>>x>>y>>theta;
    karto::RangeReadingsVector readings;std::string value;
    while(row>>value) {readings.push_back(std::stod(value));}
    if(readings.size()!=size) {std::cerr<<"scan size mismatch\n";return 3;}
    const karto::Pose2 odom(x,y,theta);++counter;
    // Upstream wrapper gate, before Mapper::Process; this is not a room tour.
    if(!wrapper_filtered && counter>1) {
      if(stamp-last_stamp<interval || counter<5) {continue;}
      const double d2=last.SquaredDistance(odom);
      const double angle=std::fabs(std::atan2(std::sin(theta-last.GetHeading()),std::cos(theta-last.GetHeading())));
      if(precise ? (d2<distance*distance && angle<heading) : d2<.8*distance*distance) {continue;}
    }
    accepted<<line<<'\n';
    last=odom;last_stamp=stamp;listener.stamp=stamp;
    karto::Pose2 prediction=odom;
    std::vector<karto::Pose2> history;
    for(const auto & previous:scans) {history.push_back(previous->GetCorrectedPose());}
    if(!scans.empty()) {
      const auto previous=scans.back()->GetCorrectedPose();
      const auto old_odom=scans.back()->GetOdometricPose();
      const double rotation=previous.GetHeading()-old_odom.GetHeading();
      const double dx=x-old_odom.GetX(),dy=y-old_odom.GetY();
      prediction=karto::Pose2(previous.GetX()+std::cos(rotation)*dx-std::sin(rotation)*dy,
        previous.GetY()+std::sin(rotation)*dx+std::cos(rotation)*dy,
        previous.GetHeading()+theta-old_odom.GetHeading());
    }
    auto scan=std::make_unique<karto::LocalizedRangeScan>(laser->GetName(),readings);
    scan->SetOdometricPose(odom);scan->SetCorrectedPose(odom);scan->SetTime(stamp);
    if(!mapper->Process(scan.get())) {continue;}
    const auto pose=scan->GetCorrectedPose();const double yaw=pose.GetHeading()-theta;
    const double tx=pose.GetX()-std::cos(yaw)*x+std::sin(yaw)*y;
    const double ty=pose.GetY()-std::sin(yaw)*x-std::cos(yaw)*y;
    double history_change=0;
    for(std::size_t i=0;i<scans.size();++i) {
      const auto changed=scans[i]->GetCorrectedPose();
      history_change=std::max(history_change,std::hypot(changed.GetX()-history[i].GetX(),changed.GetY()-history[i].GetY()));
    }
    output << stamp<<','<<x<<','<<y<<','<<theta<<','<<pose.GetX()<<','<<pose.GetY()<<','<<pose.GetHeading()<<','<<tx<<','<<ty<<','<<yaw<<','<<listener.closures<<','<<prediction.GetX()<<','<<prediction.GetY()<<','<<prediction.GetHeading()<<','<<std::hypot(pose.GetX()-prediction.GetX(),pose.GetY()-prediction.GetY())<<','<<history_change<<'\n';
    output.flush();scans.push_back(std::move(scan));
  }
  std::cout<<"PROCESSED "<<scans.size()<<" LOOP_CLOSURES "<<listener.closures<<std::endl;
  mapper->RemoveListener(&listener);
  rclcpp::shutdown();return 0;
}

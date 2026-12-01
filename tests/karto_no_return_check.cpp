// Native mapper regression only: synthetic scans, not navigation evidence.
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <karto_sdk/Karto.h>

int main()
{
  auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("no-return-native-test"));
  laser->SetMinimumRange(0.12);
  laser->SetMaximumRange(3.5);
  laser->SetRangeThreshold(3.5);
  laser->SetMinimumAngle(-karto::KT_PI);
  laser->SetMaximumAngle(karto::KT_PI);
  laser->SetAngularResolution(karto::KT_PI / 180.0);
  laser->SetOffsetPose(karto::Pose2(-0.032, 0, 0));
  karto::SensorManager::GetInstance()->RegisterSensor(laser);
  karto::RangeReadingsVector readings(laser->GetNumberOfRangeReadings(),
                                     std::numeric_limits<double>::infinity());
  karto::LocalizedRangeScan scan(laser->GetName(), readings);
  const karto::Pose2 base(1.2, -0.7, 0.6);
  scan.SetCorrectedPose(base);
  const auto bounds = scan.GetBoundingBox().GetSize();
  if (bounds.GetWidth() < 6.9 || bounds.GetHeight() < 6.9) {
    std::cerr << "no-return clearing bounds missing: " << bounds.GetWidth() << ", " << bounds.GetHeight() << '\n';
    return 1;
  }
  if (!scan.GetPointReadings(true).empty()) {
    std::cerr << "no-return rays became matching features\n";
    return 2;
  }
  for (unsigned int i = 0; i < scan.GetNumberOfRangeReadings(); ++i) {
    if (!std::isinf(scan.GetRangeReadings()[i])) {
      std::cerr << "raw no-return value changed\n";
      return 3;
    }
  }
  karto::LocalizedRangeScanVector scans{&scan};
  std::unique_ptr<karto::OccupancyGrid> grid(karto::OccupancyGrid::CreateFromScans(scans, 0.05, 2, 0.1));
  unsigned int occupied = 0;
  for (int i = 0; i < grid->GetDataSize(); ++i) {
    occupied += grid->GetDataPointer()[i] == karto::GridStates_Occupied;
  }
  if (occupied != 0) {
    std::cerr << "clearing rays created occupied endpoints\n";
    return 4;
  }
  for (double x = -0.22; x <= 0.22; x += 0.025) {
    for (double y = -0.22; y <= 0.22; y += 0.025) {
      if (x*x + y*y > 0.22*0.22) {continue;}
      const auto cell = grid->GetCoordinateConverter()->WorldToGrid(
        karto::Vector2<double>(base.GetX()+x, base.GetY()+y));
      if (!grid->IsFree(cell)) {
        std::cerr << "valid no-return observations did not clear startup disk\n";
        return 5;
      }
    }
  }
  // An unobserved sector made of NaN / too-close -Inf must stay unknown.
  for (unsigned int i = 225; i <= 315; ++i) {
    readings[i] = i%2 ? std::numeric_limits<double>::quiet_NaN() :
                       -std::numeric_limits<double>::infinity();
  }
  karto::LocalizedRangeScan invalid_sector(laser->GetName(), readings);
  invalid_sector.SetCorrectedPose(base);
  karto::LocalizedRangeScanVector sector_scans{&invalid_sector};
  std::unique_ptr<karto::OccupancyGrid> sector_grid(
    karto::OccupancyGrid::CreateFromScans(sector_scans, 0.05, 2, 0.1));
  const auto sensor = invalid_sector.GetSensorPose();
  const auto unobserved = sector_grid->GetCoordinateConverter()->WorldToGrid(
    karto::Vector2<double>(sensor.GetX()-sin(sensor.GetHeading()),
                          sensor.GetY()+cos(sensor.GetHeading())));
  if (sector_grid->IsFree(unobserved)) {
    std::cerr << "NaN or too-close rays cleared unobserved space\n";
    return 6;
  }
  std::cout << "positive infinity preserved; matching points=0; occupied endpoints=0; 0.22 m disk free\n";
  return 0;
}

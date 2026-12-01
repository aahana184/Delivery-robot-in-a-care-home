// Synthetic native regression. Private-member access is confined to this test;
// it exercises the upstream matcher without changing its production API.
#include <cmath>
#include <limits>
#include <memory>
#include <iostream>
#include <karto_sdk/Mapper.h>

struct ReferencePoints {
  using type = karto::PointVectorDouble (karto::ScanMatcher::*)(
    karto::LocalizedRangeScan *, const karto::Vector2<double> &) const;
  friend type reference_points(ReferencePoints);
};
template<class Tag, typename Tag::type Member> struct TestAccess {
  friend typename Tag::type reference_points(Tag) {return Member;}
};
template struct TestAccess<ReferencePoints, &karto::ScanMatcher::FindValidPoints>;
struct Matcher : karto::ScanMatcher {Matcher() : ScanMatcher(nullptr) {}};

int main()
{
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("mixed-matching-test"));
  laser->SetMinimumRange(.12); laser->SetMaximumRange(3.5);
  laser->SetMinimumAngle(-karto::KT_PI); laser->SetMaximumAngle(karto::KT_PI);
  laser->SetAngularResolution(karto::KT_PI/180);
  karto::SensorManager::GetInstance()->RegisterSensor(laser);
  karto::RangeReadingsVector readings(laser->GetNumberOfRangeReadings(), 1.0);
  for (unsigned i=0; i<readings.size(); ++i) {
    if (i%4==1) {readings[i]=inf;}
    if (i%4==2) {readings[i]=nan;}
    if (i%4==3) {readings[i]=-inf;}
  }
  karto::LocalizedRangeScan scan(laser->GetName(),readings);
  scan.SetCorrectedPose(karto::Pose2(1.2,-.7,.6));
  std::unique_ptr<karto::Grid<kt_int8u>> grid(karto::Grid<kt_int8u>::CreateGrid(201,201,.05));
  karto::GridIndexLookup<kt_int8u> lookup(grid.get());
  lookup.ComputeOffsets(&scan,.6,.1,.1);
  for (unsigned angle=0; angle<lookup.GetAngles().size(); ++angle) {
    auto * offsets=lookup.GetLookupArray(angle);
    if (offsets->GetSize()!=readings.size()) {return 1;}
    for (unsigned i=0; i<readings.size(); ++i) {
      if ((offsets->GetArrayPointer()[i]!=karto::INVALID_SCAN)!=std::isfinite(readings[i])) {
        std::cerr<<"active matcher changed beam alignment or admitted a nonfinite ray\n";
        return 2;
      }
    }
  }
  // Explicit reference geometry catches nonfinite points appended by the old
  // trailing iterator, including a no-return beam between valid surfaces.
  karto::PointVectorDouble points{{1,-.3},{inf,inf},{1,0},{nan,nan},
                                 {1,.3},{-inf,inf},{1,.6}};
  scan.SetPointReadings(points);
  Matcher matcher;
  auto filtered=(matcher.*reference_points(ReferencePoints{}))(&scan,{0,0});
  if (filtered.empty()) {return 3;}
  for (const auto & point : filtered) {
    if (!std::isfinite(point.GetX()) || !std::isfinite(point.GetY())) {
      std::cerr<<"reference correlation admitted a nonfinite point\n";
      return 4;
    }
  }
  std::cout<<"mixed beams retain active indices; reference correlation contains only finite hits\n";
}

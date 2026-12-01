#include <cassert>
#include <iostream>
#include "carehome_navigation/path_clearance.hpp"
using namespace carehome_navigation;
int main()
{
  ClearanceGrid g{100,100,.05,-2.,-2.,0.,std::vector<int8_t>(10000,0)};
  std::vector<Point> shifted{{0,0},{.4,0},{.7,0}};
  assert(validate_path(g,shifted,{0,0},.22,.2).empty()); // safe shifted endpoints remain legal
  g.data[40*100+61]=100; // rectangle x1.05..1.10, y0..0.05
  assert(g.clear({.7,0},.22));
  assert(validate_path(g,shifted,{0,0},.22,.2)=="endpoint clearance");
  g.data[40*100+61]=0;
  std::vector<Point> long_path{{0,0},{1.5,0}};
  assert(validate_path(g,long_path,{0,0},.22,.2).empty());
  g.data[40*100+55]=100;
  assert(validate_path(g,long_path,{0,0},.22,.2)=="remaining path clearance");
  g.data[40*100+55]=-1;
  assert(!g.segment_clear({0,0},{1.5,0},.22)); // unknown is not free
  g.data[40*100+55]=0;g.yaw=1.5707963267948966;
  assert(g.clear({-3.,-1.},.22)); // rotated origin handled geometrically
  assert(!g.clear({-2.,-2.},.22));
  g.yaw=0;g.data[40*100+55]=100;
  assert(validate_path(g,long_path,{1.2,0},.22,.2).empty()); // obstacle behind robot
  assert(!g.clear({.8,.01},.22)); // subcell positions, not just containing cell
  // Same-run recorded geometry (guard sequence 327): the master samples SLAM
  // at cell centres, then represents the sampled hit as a different rectangle.
  // A disk clear in the original grid need not be clear in the master grid.
  const double resolution=.05000000074505806;
  ClearanceGrid slam{157,162,resolution,-1.8816858151505556,-2.058275296570002,
    0.,std::vector<int8_t>(157*162,0)};
  ClearanceGrid master{480,480,resolution,-8.999999999999993,-9.449999999999987,
    0.,std::vector<int8_t>(480*480,0)};
  const Point endpoint{3.8433142701585923,3.4667247857589136};
  slam.data[108*157+123]=100;
  const Point cell_center{4.275000197812922,3.3750001911074055};
  auto master_local=master.local(cell_center);
  const int mx=std::floor(master_local.x/resolution),my=std::floor(master_local.y/resolution);
  master.data[my*480+mx]=100;
  assert(slam.clear(endpoint,.22+.2));
  assert(master.clear(endpoint,.22));
  assert(!master.clear(endpoint,.22+.2));
  // Recorded residual-readiness trial, guard1595 ->1596. Isolate the one
  // occupied SLAM cell (all other cells free in this characterization fixture).
  // A safe polyline does not guarantee exact controller tracking. A lateral
  // deviation of1.58mm crossed the REQUIRED disk; its cell centre being more
  // than0.22m away must never make this occupied rectangle harmless.
  ClearanceGrid recorded{201,238,resolution,-1.8849956897957545,-2.0716392774912284,
    0.,std::vector<int8_t>(201*238,0)};
  recorded.data[218*201+175]=100;
  const Point before{6.908868065616514,9.104620207816328};
  const Point first_bad{6.888862655102249,9.098237210331893};
  const Point stopped{6.8826065610196565,9.09641003875987};
  const Point occupied_centre{6.890004440961935,8.853360885303957};
  assert(std::sqrt(squared(difference(first_bad,occupied_centre)))>.22);
  assert(recorded.clear(before,.22));
  assert(!recorded.clear(first_bad,.22));
  assert(!recorded.clear(stopped,.22));
  // First three points are recorded; the free-space continuation to a remote
  // endpoint is synthetic test geometry, not a claimed navigation result.
  std::vector<Point> recorded_prefix{{6.900000000000002,9.100000000000017},
    {6.852317047119143,9.09921493530275},{6.830460357666017,9.111351013183612},
    {6.6,9.16},{6.540004435746528,6.503360850286229}};
  assert(validate_path(recorded,recorded_prefix,before,.22,.2).empty());
  assert(validate_path(recorded,recorded_prefix,first_bad,.22,.2)=="current footprint clearance");
  // Resolution serialization cannot explain the intersection.
  recorded.resolution=.05;
  assert(!recorded.clear(first_bad,.22));
  assert(!recorded.clear(stopped,.22));
  std::cout<<"native endpoint/path geometry passed\n";
}

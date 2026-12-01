// Behavioural geometry tests for generated commands, including stopping sweep.
#include <cassert>
#include <cmath>
#include <limits>
#include "carehome_navigation/command_sweep.hpp"
using namespace carehome_navigation;
int main(){
 ClearanceGrid grid{200,200,.01,-1.,-1.,0.,std::vector<int8_t>(40000,0)};
 // Rectangle [0.11,0.12] x [-0.21,-0.20]. Current disk is safe, yet the
 // recorded RPP forward arc will enter it during the protective horizon.
 grid.data[79*200+111]=100;
 assert(grid.clear({0.,0.},.22));
 assert(!command_sweep(grid,grid,{0.,0.},0.,.071309462,.05982317,1.2,.22,.1,true).safe);
 assert(!command_sweep(grid,grid,{0.,0.},0.,.071309462,.05982317,2.,.22,.1,false).safe);
 // Slowing alone leaves an approaching trajectory and must not authorize it.
 assert(!command_sweep(grid,grid,{0.,0.},0.,.005,.0042,1.2,.22,.1,true).safe);
 assert(command_sweep(grid,grid,{0.,0.},0.,0.,.4,1.2,.22,.1,true).safe);
 assert(command_sweep(grid,grid,{0.,0.},M_PI/2,.05,0.,1.2,.22,.1,true).safe);
 assert(!command_sweep(grid,grid,{0.,0.},M_PI/2,.05,0.,1.2,.22,.1,true,.01).safe);
 assert(command_sweep(grid,grid,{0.,0.},M_PI,.05,0.,1.2,.22,.1,true).safe);
 assert(!command_sweep(grid,grid,{0.,0.},-M_PI/2,.05,0.,1.2,.22,.1,true).safe);
 // Executed/stopping sweep: checking only endpoints of a circular command
 // misses a collision halfway round. Both endpoints are at the safe origin.
 ClearanceGrid arc{200,200,.01,-1.,-1.,0.,std::vector<int8_t>(40000,0)};
 arc.data[112*200+112]=100;
 assert(arc.clear({0.,0.},.02));
 assert(!command_sweep(arc,arc,{0.,0.},0.,.2,M_PI/2,4.,.02,.01,false).safe);
 // Master-only occupied or unknown evidence independently vetoes commands.
 auto free=grid;free.data[79*200+111]=0;
 assert(!command_sweep(free,grid,{0.,0.},0.,.0713,.06,1.2,.22,.1,true).safe);
 grid.data[79*200+111]=-1;
 assert(!command_sweep(free,grid,{0.,0.},0.,.0713,.06,1.2,.22,.1,true).safe);
 assert(!command_sweep(free,free,{0.,0.},0.,std::numeric_limits<double>::quiet_NaN(),0.,1.2,.22,.1,true).safe);
 // A predicted20ms reserve excursion must not release the actual authority's
 // budget. The one-second0.05m lease plus0.05m stopping tail exceeds0.076m.
 ClearanceGrid brief{2000,1600,.0005,-.5,-.4,0.,std::vector<int8_t>(3200000,0)};
 brief.data[800*2000+408]=100;brief.data[800*2000+1691]=100;
 assert(brief.clear({0,0},.27)&&!brief.clear({0,0},.32));
 assert(brief.clear({.025,0},.32)&&!brief.clear({.05,0},.32));
 assert(!command_sweep(brief,brief,{0,0},0,.05,0,1,.27,.05,false,.026).safe);
 // Even current grid clearance cannot release a pending authority budget.
 assert(!command_sweep(free,free,{0,.5},0,.05,0,1,.27,.05,false,.026,true).safe);
}

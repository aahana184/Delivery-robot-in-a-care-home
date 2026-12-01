// Synthetic distance ledger regression; no navigation evidence.
#include <cassert>
#include <cmath>
#include "carehome_navigation/transition_odometry.hpp"
using namespace carehome_navigation;
int main(){
 TransitionOdometry odom;odom.update(1000000000,{0.,0.});TransitionBudget budget;
 auto state=budget.observe(odom,false,true,true,.5);assert(state.valid&&state.remaining==.5);
 for(int i=1;i<=7;++i)odom.update(1000000000+i*20000000,{i*.05,0.});
 state=budget.observe(odom,false,true,true,.5);assert(state.valid&&std::abs(state.remaining-.15)<1e-12);
 const auto episode=state.episode;
 // Replan, cancellation, and replacement are intentionally not reset APIs.
 for(int i=0;i<5;++i){state=budget.observe(odom,false,true,true,.5);assert(state.episode==episode&&std::abs(state.remaining-.15)<1e-12);}
 state=budget.observe(odom,false,false,true,.5);assert(!state.valid); // TF newer than distance evidence
 state=budget.observe(odom,false,true,false,.5);assert(!state.valid); // stale evidence
 state=budget.observe(odom,false,true,true,.6);assert(!state.valid); // never enlarge allowance
 odom.update(1160000000,{.36,0.});state=budget.observe(odom,true,true,true,.5);assert(state.valid&&state.full_reserve);
 state=budget.observe(odom,false,true,true,.5);assert(state.valid&&state.episode>episode&&state.remaining==.5);
 odom.invalidate();state=budget.observe(odom,false,true,true,.5);assert(!state.valid);
 odom.update(1180000000,{.37,0.});state=budget.observe(odom,false,true,true,.5);assert(!state.valid); // valid sample cannot repair discontinuous episode
}

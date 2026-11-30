"""Policy/transport regressions only; no simulated navigation success."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as S
from tests.test_candidate_preflight import Check,Planner,ready
from carehome_navigation.exploration import ExplorationPolicy,FrontierGoal,Survey,Grid,survey
from carehome_navigation.preflight import CandidatePreflight
REASON='BLOCKED_START: insufficient transition stopping clearance'
def blocked(frontiers=20):return S(frontier_cells=frontiers,goals=(),start_valid=True,dual_grid=True,blocked_start=REASON)
class BlockedStartTests(unittest.TestCase):
 def test_new_local_unsafe_grid_cannot_restart_an_existing_start_wait(self):
  g=Grid(100,100,.1,tuple(100 if x<10 else 0 for y in range(100) for x in range(100)))
  hint=S(valid=True,accepted=True,stopping_allowance=.05)
  view=survey(g,(1.1,5.),master=g,clearance=.22,tracking_allowance=.1,goal_tolerance=.2,start_admission=hint)
  p=ExplorationPolicy();self.assertEqual(p.choose(blocked(),0,1).status,'WAIT')
  self.assertEqual(p.choose(view,2,2).status,'WAIT')
  self.assertEqual(p.choose(view,5,3).status,'FAILED')
  self.assertEqual(p.total_attempts,0)
 def test_reduced_authoritative_stopping_allowance_reconsiders_cached_connector(self):
  class MotionCheck(Check):
   allowance=.08
   def call_async(self,request):
    self.calls.append(request)
    return ready(S(valid=True,accepted=self.allowance==.05,reason='' if self.allowance==.05 else 'start transition distance exhausted',epoch='e',episode=1,stamp=self.stamp,odom_stamp=self.stamp,remaining=.15,path=S(poses=[1,2]),stopping_allowance=self.allowance))
  check=MotionCheck();planner=Planner();gate=CandidatePreflight(check,lambda path=None:S(path=path),planner,lambda g:g,lambda:None,lambda *a:None)
  p=ExplorationPolicy();view=Survey(20,(FrontierGoal(1.,1.,0.,1.),),True,True)
  def drive(now):
   for i in range(12):
    result=gate.filter(view,'same-grids-pose-episode',p,now,i/100)
    if result is not None:return result
   self.fail('component filter did not settle')
  self.assertFalse(drive(10.).goals);self.assertEqual(len(planner.calls),1)
  check.allowance=.05;check.stamp=12.
  gate.state(12.,1.);gate.state(12.,1.1) # fresh authoritative motion evidence
  self.assertEqual(drive(12.).goals,view.goals)
  self.assertEqual(len(planner.calls),2);self.assertEqual(p.total_attempts,0)
 def test_changed_timestamps_and_revisions_do_not_renew_blocked_start_deadline(self):
  p=ExplorationPolicy()
  for second in range(15):self.assertEqual(p.choose(blocked(),second,second).status,'WAIT')
  result=p.choose(blocked(),15,1000);self.assertEqual(result.status,'FAILED');self.assertIn('BLOCKED_START',result.reason)
  self.assertEqual(p.total_attempts,0);self.assertEqual(p.pose_attempts,{})
 def test_changed_safe_evidence_permits_progress_without_renewing_budgets(self):
  p=ExplorationPolicy();self.assertEqual(p.choose(blocked(),0,1).status,'WAIT')
  g=FrontierGoal(1.,1.,0.,1.);self.assertEqual(p.choose(Survey(20,(g,),True,True),5,2).status,'GOAL')
  self.assertEqual(p.total_attempts,1);self.assertEqual(p.work_limit,240)
 def test_blocked_start_never_becomes_complete_and_does_not_extend_run_timeout(self):
  p=ExplorationPolicy(timeout_s=2)
  self.assertEqual(p.choose(blocked(0),0,1).status,'WAIT')
  self.assertEqual(p.choose(blocked(0),2,2).status,'TIMEOUT')
 def test_late_global_start_rejection_stops_other_candidates_without_navigation_work(self):
  class GlobalCheck(Check):
   def call_async(self,request):
    self.calls.append(request);return ready(S(valid=True,accepted=False,reason=REASON,epoch='e',episode=1,stamp=10.,odom_stamp=10.,remaining=.5,path=S(poses=[])))
  check=GlobalCheck();planner=Planner();gate=CandidatePreflight(check,lambda path=None:S(path=path),planner,lambda g:g,lambda:None,lambda *a:None)
  policy=ExplorationPolicy();view=Survey(20,(FrontierGoal(1.,1.,0.,1.),FrontierGoal(2.,1.,0.,2.)),True,True)
  result=None
  for i in range(10):
   result=gate.filter(view,'unchanged',policy,10.,i/100)
   if result is not None:break
  self.assertEqual(result.goals,());self.assertEqual(result.blocked_start,REASON)
  for i in range(10):gate.filter(view,'unchanged',policy,10.,.2+i/100)
  self.assertEqual(len(planner.calls),1);self.assertEqual(gate.work,1);self.assertEqual(policy.total_attempts,0)
 def test_blocked_hint_does_not_invoke_planner_or_consume_preflight_work(self):
  check=Check();planner=Planner();gate=CandidatePreflight(check,lambda path=None:S(path=path),planner,lambda g:g,lambda:None,lambda *a:None)
  view=replace(Survey(20,(),True,True),blocked_start=REASON)
  for i in range(10):self.assertEqual(gate.filter(view,'same',ExplorationPolicy(),10.,i).goals,())
  self.assertEqual(planner.calls,[]);self.assertEqual(gate.work,0)

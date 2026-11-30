"""Synthetic transport boundary; actual policy accounting and gate, no live evidence."""
import sys,unittest
from pathlib import Path
from concurrent.futures import Future
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.exploration import FrontierGoal,Survey,ExplorationPolicy
from carehome_navigation.preflight import CandidatePreflight

def ready(value):
 f=Future();f.set_result(value);return f
class Check:
 def __init__(self,accepted=True,stamp=10.):self.calls=[];self.accepted=accepted;self.stamp=stamp
 def service_is_ready(self):return True
 def call_async(self,req):
  accepted=self.accepted or req.path is None
  self.calls.append(req);return ready(S(valid=True,accepted=accepted,reason='' if accepted else 'start transition distance exhausted',epoch='epoch',episode=1,stamp=self.stamp,odom_stamp=self.stamp,remaining=.149,path=S(poses=[1,2])))
class Planner:
 def __init__(self):self.calls=[]
 def server_is_ready(self):return True
 def send_goal_async(self,goal):
  self.calls.append(goal);return ready(S(accepted=True,get_result_async=lambda:ready(S(status=4,result=S(error_code=0,path=S(poses=[1,2]))))))
class CandidatePreflightTests(unittest.TestCase):
 def gate(self,check):
  self.planner=Planner();return CandidatePreflight(check,lambda path=None:S(path=path),self.planner,lambda g:g,lambda:None,lambda *a:None)
 def drive(self,gate,view,policy,context='same',now=10.):
  for i in range(12):
   result=gate.filter(view,context,policy,now,float(i)/100)
   if result is not None:return result
  self.fail('preflight did not settle')
 def test_overbudget_never_consumes_a_navigation_attempt_and_unchanged_rejection_is_not_replanned(self):
  gate=self.gate(Check(False));p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.,'g',(),start_evidence='s'),),True,True)
  filtered=self.drive(gate,view,p);self.assertFalse(filtered.goals);self.assertEqual(p.total_attempts,0)
  filtered=self.drive(gate,view,p);self.assertFalse(filtered.goals);self.assertEqual(len(self.planner.calls),1)
  self.drive(gate,view,p,context='changed-grid');self.assertEqual(len(self.planner.calls),2)
 def test_only_current_complete_native_certificate_can_reach_policy_dispatch(self):
  gate=self.gate(Check());p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  filtered=self.drive(gate,view,p);self.assertEqual(p.choose(filtered,10.,1).status,'GOAL');self.assertEqual(p.total_attempts,1)
 def test_stale_or_restarted_authority_never_authorizes_submission(self):
  gate=self.gate(Check(stamp=9.));p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  result=self.drive(gate,view,p);self.assertFalse(result.goals)
  self.assertEqual(p.total_attempts,0);self.assertEqual(len(self.planner.calls),1)
 def test_new_grid_evidence_cannot_reset_finite_preflight_work_or_charge_navigation_budget(self):
  gate=self.gate(Check(False));p=ExplorationPolicy(timeout_s=2,retry_s=2,max_attempts=1)
  view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  self.drive(gate,view,p)
  with self.assertRaisesRegex(RuntimeError,'work budget'):
   self.drive(gate,view,p,context='new-grid')
  self.assertEqual(p.total_attempts,0)
 def test_authority_epoch_change_is_not_a_new_allowance(self):
  gate=self.gate(Check());gate.epoch='previous';p=ExplorationPolicy()
  view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  with self.assertRaisesRegex(RuntimeError,'restarted'):
   self.drive(gate,view,p)
  self.assertEqual(p.total_attempts,0)

 def test_absolute_ros_time_cannot_bypass_elapsed_policy_cooldown(self):
  gate=self.gate(Check(stamp=1000.));p=ExplorationPolicy();g=FrontierGoal(1.,1.,0.,1.)
  p.eligible[g.key]=25.
  view=Survey(10,(g,),True,True)
  result=gate.filter(view,'same',p,1000.,1.,policy_now=10.)
  self.assertEqual(result.goals,());self.assertEqual(len(self.planner.calls),0)

 def test_cooling_candidate_does_not_starve_an_eligible_alternative_with_nonzero_origin(self):
  gate=self.gate(Check(stamp=1100.));p=ExplorationPolicy()
  a,b=FrontierGoal(1.,1.,0.,1.),FrontierGoal(2.,1.,0.,2.)
  p.eligible[a.key]=115.
  view=Survey(10,(a,b),True,True)
  for i in range(12):
   result=gate.filter(view,'same',p,1100.,float(i)/100,policy_now=100.)
   if result is not None:break
  self.assertEqual(result.goals,(b,));self.assertEqual(self.planner.calls,[b])

class CandidateFairnessTests(unittest.TestCase):
 gate=CandidatePreflightTests.gate
 drive=CandidatePreflightTests.drive
 def test_native_preflight_services_unvisited_region_before_changed_nearby_evidence(self):
  gate=self.gate(Check());p=ExplorationPolicy()
  a,b=FrontierGoal(1.,1.,0.,1.,'changed'),FrontierGoal(5.,1.,0.,8.,'new')
  p.attempts[a.key]=8
  view=Survey(10,(a,b),True,True)
  self.assertEqual(self.drive(gate,view,p).goals,(b,))
  self.assertEqual(self.planner.calls,[b]);self.assertEqual(p.total_attempts,0)
 def test_policy_and_preflight_share_order_without_coarse_region_exclusion(self):
  p=ExplorationPolicy();a,b=FrontierGoal(1.,1.,0.,1.),FrontierGoal(5.,1.,0.,8.)
  p.attempts[a.key]=8
  self.assertEqual(p.choose(Survey(10,(a,b),True,True),10.,1).goal,b)
  p.pose_attempts[b.pose_key]=p.max_attempts
  self.assertEqual(p.choose(Survey(10,(a,b),True,True),11.,1).goal,a)
 def test_equal_service_counts_keep_shortest_path_priority(self):
  p=ExplorationPolicy();a,b=FrontierGoal(1.,1.,0.,1.),FrontierGoal(5.,1.,0.,8.)
  self.assertEqual(p.choose(Survey(10,(b,a),True,True),10.,1).goal,a)

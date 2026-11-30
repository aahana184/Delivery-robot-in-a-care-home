"""Synthetic transport/clock regressions, not real Gazebo navigation evidence."""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace as S
from concurrent.futures import Future
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.preflight import CandidatePreflight
from carehome_navigation.exploration import ExplorationPolicy,FrontierGoal,Survey
from tests.test_candidate_preflight import ready,Planner

def reply(*,valid=True,reason='',stamp=10.,remaining=.149,epoch='same'):
 return S(valid=valid,accepted=valid,reason=reason,epoch=epoch,stamp=stamp,
          odom_stamp=stamp,remaining=remaining,episode=7,stopping_allowance=.05,path=S(poses=[1,2]))
class Check:
 def __init__(self):self.result=reply();self.calls=[]
 def service_is_ready(self):return True
 def call_async(self,r):self.calls.append(r);return ready(self.result)
 def remove_pending_request(self,f):pass
class FreshnessTests(unittest.TestCase):
 def setup_gate(self):
  self.check=Check();self.planner=Planner();self.events=[]
  self.gate=CandidatePreflight(self.check,lambda path=None:S(path=path),self.planner,lambda g:g,lambda:None,lambda *args:self.events.append(args))
  return self.gate
 def test_temporary_evidence_loss_waits_then_recovers_without_renewing_allowance(self):
  g=self.setup_gate();self.check.result=reply(valid=False,reason='EVIDENCE_UNAVAILABLE: TF stamp too old')
  self.assertIsNone(g.state(10.,0.));self.assertIsNone(g.state(10.,.01))
  self.assertIsNone(g.last_state);self.assertFalse(self.planner.calls)
  self.check.result=reply(stamp=10.2)
  self.assertIsNone(g.state(10.2,.21));s=g.state(10.2,.22)
  self.assertEqual(s.remaining,.149);self.assertEqual(s.episode,7)
 def test_persistent_staleness_fails_on_steady_bound_even_if_ros_time_pauses(self):
  g=self.setup_gate();self.check.result=reply(valid=False,reason='EVIDENCE_UNAVAILABLE: map TF stale')
  for steady in [0.,.01,.2,.21,1.,1.01,3.,3.01]:self.assertIsNone(g.state(10.,steady))
  with self.assertRaisesRegex(RuntimeError,'evidence.*5'):
   g.state(10.,5.1)
  self.assertFalse(self.planner.calls)
 def test_real_ledger_corruption_is_not_reclassified_as_a_transient(self):
  g=self.setup_gate();self.check.result=reply(valid=False,reason='LEDGER_INVALID: odometry generation changed')
  g.state(10.,0.)
  with self.assertRaisesRegex(RuntimeError,'LEDGER_INVALID'):g.state(10.,.01)
 def test_epoch_change_is_fatal_even_when_new_authority_evidence_is_stale(self):
  g=self.setup_gate();g.epoch='previous';self.check.result=reply(valid=False,reason='EVIDENCE_UNAVAILABLE: map stale')
  g.state(10.,0.)
  with self.assertRaisesRegex(RuntimeError,'restarted'):g.state(10.,.01)
 def test_native_check_retries_same_complete_path_without_replanning_or_navigation_attempts(self):
  g=self.setup_gate();p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  # Reach native full-path phase, then simulate temporary evidence loss.
  for i in range(3):self.assertIsNone(g.filter(view,'same',p,10.,i*.01))
  self.check.result=reply(valid=False,reason='EVIDENCE_UNAVAILABLE: TF stale')
  # Replace already completed transport response, not production state.
  goal,key,phase,future,sent=g.pending;self.assertEqual(phase,'check')
  g.pending=(goal,key,phase,ready(self.check.result),sent)
  self.assertIsNone(g.filter(view,'same',p,10.,.04))
  self.assertFalse(g.rejected);self.assertEqual(g.work,1)
  self.check.result=reply(stamp=10.2)
  result=None
  for i in range(20):
   result=g.filter(view,'same',p,10.2,.2+i*.02)
   if result is not None:break
  self.assertIsNotNone(result);self.assertTrue(result.goals)
  self.assertEqual(len(self.planner.calls),1);self.assertEqual(p.total_attempts,0)
 def test_fresh_hint_cannot_reset_full_connector_reassessment_bound(self):
  g=self.setup_gate();p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  # Repeat fresh hints followed by stale complete-path certificates. The whole
  # outage is bounded; a hint alone must not count as execution readiness.
  for i in range(3):g.filter(view,'same',p,10.,i*.01)
  goal,key,phase,future,sent=g.pending
  g.pending=(goal,key,phase,ready(reply(valid=False,reason='EVIDENCE_UNAVAILABLE: TF stale')),sent)
  g.filter(view,'same',p,10.,.04)
  g.state_pending=(ready(reply(stamp=10.2)),.1)
  g.filter(view,'same',p,10.2,.2)
  self.assertIsNotNone(g.evidence_wait_since)
  with self.assertRaisesRegex(RuntimeError,'evidence.*5'):
   g.state(10.2,5.1)
 def test_malformed_positive_ledger_is_hard_failure_not_evidence_wait(self):
  g=self.setup_gate();self.check.result=reply(remaining=-.01)
  g.state(10.,0.)
  with self.assertRaisesRegex(RuntimeError,'LEDGER_INVALID'):g.state(10.,.01)

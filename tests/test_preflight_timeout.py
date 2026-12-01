"""Synthetic transport futures exercise real selector; not navigation evidence."""
import sys,unittest
from pathlib import Path
from concurrent.futures import Future
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.preflight import CandidatePreflight
from carehome_navigation.exploration import ExplorationPolicy,FrontierGoal,Survey
from tests.test_preflight_freshness import reply
from tests.test_candidate_preflight import ready,Planner
class Check:
 def __init__(self):self.calls=[];self.slow=Future();self.now=10.
 def service_is_ready(self):return True
 def call_async(self,r):
  self.calls.append(r)
  if r.path is not None and sum(c.path is not None for c in self.calls)==1:return self.slow
  return ready(reply(stamp=self.now))
class TimeoutTests(unittest.TestCase):
 def setup_gate(self):
  self.check=Check();self.planner=Planner();self.events=[];self.policy=ExplorationPolicy()
  self.gate=CandidatePreflight(self.check,lambda path=None:S(path=path),self.planner,lambda g:g,lambda:None,lambda k,d:self.events.append((k,d)))
  self.a=FrontierGoal(1.,1.,0.,1.,'a');self.b=FrontierGoal(2.,1.,0.,2.,'b');self.view=Survey(10,(self.a,self.b),True,True)
  for i in range(3):self.assertIsNone(self.gate.filter(self.view,'same',self.policy,10.,i*.01))
 def test_timeout_never_authorizes_or_enqueues_more_work_until_old_call_settles(self):
  self.setup_gate()
  self.assertIsNone(self.gate.filter(self.view,'same',self.policy,15.2,5.2))
  for t in [5.3,6.,7.]:self.assertIsNone(self.gate.filter(self.view,'same',self.policy,15.+t,t))
  self.assertEqual(len(self.check.calls),1);self.assertEqual(len(self.planner.calls),1);self.assertEqual(self.policy.total_attempts,0)
 def test_late_positive_is_discarded_and_an_alternative_requires_fresh_authority_and_certificate(self):
  self.setup_gate();self.gate.filter(self.view,'same',self.policy,15.2,5.2)
  self.check.now=16.;self.check.slow.set_result(reply(stamp=16.))
  result=None
  for i in range(20):
   result=self.gate.filter(self.view,'same',self.policy,16.,6.+i*.01)
   if result is not None:break
  self.assertIsNotNone(result);self.assertEqual(result.goals,(self.b,));self.assertEqual(self.planner.calls,[self.a,self.b]);self.assertEqual(self.policy.total_attempts,0)
  self.assertTrue(any(c.path is None for c in self.check.calls))
 def test_never_settling_check_reports_specific_inability_to_continue(self):
  self.setup_gate();self.gate.filter(self.view,'same',self.policy,15.2,5.2)
  with self.assertRaisesRegex(RuntimeError,'did not settle|continued assessment'):
   self.gate.filter(self.view,'same',self.policy,20.3,10.3)
  self.assertEqual(len(self.check.calls),1)
 def test_late_response_cannot_hide_authority_restart(self):
  self.setup_gate();self.gate.epoch='previous';self.gate.filter(self.view,'same',self.policy,15.2,5.2)
  self.check.slow.set_result(reply(stamp=16.));self.check.now=16.
  with self.assertRaisesRegex(RuntimeError,'restarted'):
   for i in range(5):self.gate.filter(self.view,'same',self.policy,16.,6.+i*.01)
 def test_completed_native_timeout_is_candidate_failure_even_when_its_stamp_expired(self):
  self.setup_gate();self.check.slow.set_result(reply(stamp=10.,reason='CANDIDATE_TIMEOUT: geometry work bound exceeded'))
  self.check.slow.result().accepted=False;self.check.now=11.
  result=None
  for i in range(20):
   result=self.gate.filter(self.view,'same',self.policy,11.,1.+i*.01)
   if result is not None:break
  self.assertIsNotNone(result);self.assertEqual(result.goals,(self.b,));self.assertEqual(self.planner.calls,[self.a,self.b])
 def test_a_stale_geometry_negative_is_not_retried_as_missing_authority_evidence(self):
  self.setup_gate();r=reply(stamp=10.,reason='remaining path clearance');r.accepted=False;self.check.slow.set_result(r);self.check.now=11.
  for i in range(20):
   result=self.gate.filter(self.view,'same',self.policy,11.,1.+i*.01)
   if result is not None:break
  self.assertEqual(result.goals,(self.b,));self.assertEqual(len(self.planner.calls),2)
 def test_late_planner_acceptance_cancellation_ack_does_not_settle_work(self):
  check=Check();ack=Future();terminal=Future();cancel=[]
  handle=S(accepted=True,get_result_async=lambda:terminal,cancel_goal_async=lambda:cancel.append(True) or ready(S()))
  planner=S(server_is_ready=lambda:True,send_goal_async=lambda goal:ack)
  gate=CandidatePreflight(check,lambda path=None:S(path=path),planner,lambda g:g,lambda:None,lambda *a:None)
  p=ExplorationPolicy();view=Survey(10,(FrontierGoal(1.,1.,0.,1.),),True,True)
  self.assertIsNone(gate.filter(view,'same',p,10.,0.))
  self.assertIsNone(gate.filter(view,'same',p,15.2,5.2));ack.set_result(handle)
  self.assertIsNone(gate.filter(view,'same',p,16.,6.));self.assertEqual(len(cancel),1)
  self.assertIsNone(gate.filter(view,'same',p,16.,6.1));self.assertEqual(len(check.calls),0)
  terminal.set_result(S(status=5))
  self.assertIsNone(gate.filter(view,'same',p,16.,6.2));self.assertIsNone(gate.pending);self.assertEqual(p.total_attempts,0)
 def test_timed_out_authority_query_retains_one_future_instead_of_enqueuing_duplicates(self):
  f=Future();calls=[];client=S(service_is_ready=lambda:True,call_async=lambda r:calls.append(r) or f)
  gate=CandidatePreflight(client,lambda path=None:S(path=path),None,None,lambda:None,lambda *a:None)
  for t in [0.,1.1,1.2,2.,4.]:self.assertIsNone(gate.state(10.,t))
  self.assertEqual(len(calls),1)
  with self.assertRaisesRegex(RuntimeError,'evidence.*5'):gate.state(10.,6.2)
  self.assertEqual(len(calls),1)
 def test_superseded_context_cannot_authorize_its_old_positive_reply(self):
  self.setup_gate();newview=Survey(10,(self.b,),True,True)
  self.assertIsNone(self.gate.filter(newview,'new-context',self.policy,10.1,.1))
  self.check.now=10.2;self.check.slow.set_result(reply(stamp=10.2))
  for i in range(20):
   result=self.gate.filter(newview,'new-context',self.policy,10.2,.2+i*.01)
   if result is not None:break
  self.assertEqual(result.goals,(self.b,));self.assertEqual(self.planner.calls,[self.a,self.b])
 def test_fresh_geometric_rejection_resolves_input_wait_before_alternative_assessment(self):
  class SequenceCheck(Check):
   def call_async(inner,r):
    inner.calls.append(r);n=sum(c.path is not None for c in inner.calls)
    if r.path is None:return ready(reply(stamp=10.))
    if n==1:return ready(reply(valid=False,reason='EVIDENCE_UNAVAILABLE: TF stale',stamp=10.))
    v=reply(stamp=10.,reason='remaining path clearance');v.accepted=False;return ready(v)
  check=SequenceCheck();events=[];p=ExplorationPolicy();a=FrontierGoal(1.,1.,0.,1.)
  gate=CandidatePreflight(check,lambda path=None:S(path=path),Planner(),lambda g:g,lambda:None,lambda k,d:events.append((k,d)))
  for i in range(30):
   gate.filter(Survey(10,(a,),True,True),'same',p,10.,i*.02)
   if any(d.get('reason')=='remaining path clearance' for k,d in events if k=='candidate_preflight'):break
  self.assertTrue(any(k=='preflight_evidence_wait' for k,d in events))
  self.assertIsNone(gate.evidence_wait_since)

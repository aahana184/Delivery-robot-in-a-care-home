"""Synthetic action protocol regressions, not physical navigation evidence.

Catches poisoning endpoint feasibility with a correlated transient freshness
failure; all actual policy, manager, slot and bridge bookkeeping stay real.
"""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as S
import unittest
import importlib.util
import os
import subprocess
import tempfile
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'),str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_task_manager')]
from carehome_navigation.exploration import ExplorationRunner,FrontierGoal,Survey
from carehome_task_manager.nav2_bridge import Nav2Bridge
from task_manager.mocks import ManualClock
from tests.test_ros_boundary import FakeClient,FakeHandle

class EvidenceFailureTests(unittest.TestCase):
 def setup_runner(self):
  clock=ManualClock(1);client=FakeClient();bridge=Nav2Bridge(client,lambda a:a.destination_id,steady_clock=clock)
  runner=ExplorationRunner(bridge,clock,'run','session');bridge.manager=runner.manager
  goal=FrontierGoal(1.,1.,0.,1.,'unchanged-endpoint',(),start_evidence='start')
  view=Survey(12,(goal,),True,dual_grid=True);runner.tick(view,1);runner.goal_stamp=1.
  handle=FakeHandle();client.sent[-1][1].set_result(handle)
  return runner,clock,client,goal,view,handle
 def audit(self,**changes):
  return dict({'accepted':False,'initial_admission':False,'role':'planning','goal_stamp':1.,'requested_goal':[1.,1.],'reason':'EVIDENCE_UNAVAILABLE: odometry stamp/receipt/TF coverage not fresh'},**changes)
 def terminal(self,r,clock,handle,status=6):
  handle.result.set_result(S(status=status,result=S(error_code=0,error_msg='')));clock.advance(1);r.tick(None,2)
 def test_transient_failure_does_not_blacklist_geometry_after_terminal_and_cooldown(self):
  r,clock,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit())
  clock.advance(20);r.tick(v,2)
  self.assertFalse(r.quiescent);self.assertEqual(r.policy.total_attempts,1) # diagnostic is not terminal
  self.terminal(r,clock,h);self.assertTrue(r.quiescent)
  r.tick(v,3);self.assertEqual(r.policy.total_attempts,1) # cooldown still applies
  clock.advance(15);r.tick(v,4)
  self.assertEqual(r.policy.total_attempts,2);self.assertIsNotNone(r.current)
  self.assertEqual(r.current[1],g);self.assertFalse(r.quiescent)
 def test_transient_retries_do_not_reset_pose_or_total_budgets(self):
  r,clock,client,g,v,h=self.setup_runner()
  for n in range(3):
   r.goal_stamp=clock();r.admission_rejected(self.audit(goal_stamp=clock()))
   self.terminal(r,clock,h);clock.advance(15);r.tick(v,n+3)
   if n<2:
    self.assertEqual(r.policy.total_attempts,n+2)
    h=FakeHandle();client.sent[-1][1].set_result(h)
  self.assertEqual(r.policy.total_attempts,3);self.assertEqual(r.policy.pose_attempts[g.pose_key],3)
  self.assertTrue(r.quiescent);self.assertIsNone(r.current);self.assertNotEqual(r.outcome,'COMPLETE')
 def test_unrelated_late_audits_cannot_reopen_failed_endpoint(self):
  for patch in ({'goal_stamp':0.},{'goal_stamp':float('nan')},{'requested_goal':[1.2,1.]},{'role':'execution'},{'accepted':True}):
   with self.subTest(patch=patch):
    r,c,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit(**patch));self.terminal(r,c,h);c.advance(15);r.tick(v,3)
    self.assertEqual(r.policy.total_attempts,1)
 def test_geometry_ledger_and_restarted_authority_failures_remain_deferred(self):
  for reason in ('endpoint clearance','LEDGER_INVALID: episode odometry discontinuity','stale, restarted or invalid transition authority'):
   with self.subTest(reason=reason):
    r,c,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit(reason=reason));self.terminal(r,c,h);c.advance(15);r.tick(v,3)
    self.assertEqual(r.policy.total_attempts,1)
 def test_later_geometry_failure_overrides_a_transient_diagnostic(self):
  r,c,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit());r.admission_rejected(self.audit(reason='endpoint clearance'))
  self.terminal(r,c,h);c.advance(15);r.tick(v,3);self.assertEqual(r.policy.total_attempts,1)
 def test_cancelled_goal_is_not_reopened_as_a_transient_failure(self):
  r,c,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit());self.terminal(r,c,h,status=5)
  c.advance(15);r.tick(v,3);self.assertEqual(r.policy.total_attempts,1)
 def test_success_or_later_valid_plan_does_not_keep_a_stale_transient_flag(self):
  for status,accepted in ((4,False),(6,True)):
   with self.subTest(status=status,accepted=accepted):
    r,c,client,g,v,h=self.setup_runner();r.admission_rejected(self.audit())
    if accepted:r.admission_rejected(self.audit(accepted=True,reason=''))
    self.terminal(r,c,h,status=status);c.advance(15);r.tick(v,3)
    self.assertEqual(r.policy.total_attempts,1)

@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'requires built Jazzy BT; synthetic ROS service protocol')
class NativeEvidenceReasonTests(unittest.TestCase):
 def test_bt_preserves_transient_reason_but_stops_for_all_invalid_evidence(self):
  from ament_index_python.packages import get_package_prefix
  root=Path(__file__).resolve().parents[1]
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)
   (p/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(evidence_failure_test)\n'+''.join('find_package('+name+' REQUIRED)\n' for name in ('ament_cmake','rclcpp','behaviortree_cpp','tf2_ros','nav_msgs','nav2_msgs','std_msgs','carehome_interfaces'))+'add_executable(check "'+str(root/'tests/evidence_failure_bt_check.cpp')+'")\nament_target_dependencies(check rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs std_msgs carehome_interfaces)\n')
   for cmd in (['cmake','-S',d,'-B',str(p/'build')],['cmake','--build',str(p/'build'),'-j2']):
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=90);self.assertEqual(r.returncode,0,r.stdout+r.stderr)
   lib=Path(get_package_prefix('carehome_navigation'))/'lib/libcarehome_exploration_plan_bt_node.so'
   r=subprocess.run([str(p/'build/check'),str(lib)],env=dict(os.environ,ROS_DOMAIN_ID='168',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),capture_output=True,text=True,timeout=15)
   self.assertEqual(r.returncode,0,r.stdout+r.stderr)

if __name__=='__main__':unittest.main()

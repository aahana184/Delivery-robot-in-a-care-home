"""Pure oracle regressions, NOT physical navigation evidence."""
import importlib.util,unittest
from pathlib import Path
spec=importlib.util.spec_from_file_location('transition_evidence',Path(__file__).resolve().parents[1]/'simulation/transition_tracking_evidence.py')
evidence=importlib.util.module_from_spec(spec);spec.loader.exec_module(evidence)
class EvidenceTests(unittest.TestCase):
 def samples(self,end=3,moving=False):
  return [{'stamp':i*.05,'linear_speed':.05 if moving else 0.,'yaw_speed':0.,'speed_m_s':.05 if moving else 0.,'yaw_speed_rad_s':0.} for i in range(round(end/.05)+1)]
 def test_truncated_moving_or_missing_tail_cannot_prove_stopping(self):
  rows=self.samples(.2,True)
  self.assertTrue(evidence.stopping_evidence_errors(rows,rows,0,.2,0,False))
  self.assertTrue(evidence.stopping_evidence_errors(rows,rows,0,.2,0,True))
  rows=self.samples();self.assertFalse(evidence.stopping_evidence_errors(rows,rows,0,3,0,True))
  self.assertTrue(evidence.stopping_evidence_errors(rows,rows[::10],0,3,0,True))
  rows[-1]['yaw_speed']=.1
  self.assertTrue(evidence.stopping_evidence_errors(rows,self.samples(),0,3,0,True))
  # A silent/zero command stream is insufficient if the body is still coasting.
  self.assertFalse(evidence.motionless_evidence(self.samples(),self.samples(.2,True)))
  self.assertTrue(evidence.motionless_evidence(self.samples(),self.samples()))
 def test_controller_rejection_requires_actual_aborted_no_valid_control(self):
  result={'negative_command_test':True,'status':6,'error_code':104}
  def terminal(status,code):return {'details':{'status':status,'result':{'error_code':code}}}
  self.assertFalse(evidence.terminal_evidence_errors(result,terminal(6,104),True,[{'accepted':False}]))
  for status,code in [(4,0),(5,0),(6,105)]:
   self.assertTrue(evidence.terminal_evidence_errors(result,terminal(status,code),True,[{'accepted':False}]))
  self.assertTrue(evidence.terminal_evidence_errors({**result,'error':'harness failed'},terminal(6,104),True,[{}]))
  self.assertTrue(evidence.terminal_evidence_errors(result,None,False,[]))

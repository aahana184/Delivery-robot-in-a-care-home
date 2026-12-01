"""Shared native stopping contract; synthetic geometry, not live evidence."""
import shutil,subprocess,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
class SharedStoppingContractTests(unittest.TestCase):
 def test_actual_start_entire_connector_and_stopping_budget_are_required(self):
  compiler=shutil.which('c++')
  if not compiler:self.skipTest('C++ compiler unavailable')
  with tempfile.TemporaryDirectory() as d:
   exe=Path(d)/'check';r=subprocess.run([compiler,'-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/shared_stopping_contract.cpp'),'-o',str(exe)],capture_output=True,text=True)
   self.assertEqual(r.returncode,0,r.stdout+r.stderr)
   r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stdout+r.stderr)

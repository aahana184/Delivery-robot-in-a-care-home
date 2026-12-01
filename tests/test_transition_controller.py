"""Command/stopping geometry regressions; real controller trials are separate."""
from pathlib import Path
import gzip
import shutil,subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
class CommandSweepTests(unittest.TestCase):
 def test_recorded_geometric_escape_does_not_authorize_insufficient_stopping_clearance(self):
  compiler=shutil.which('c++')
  if not compiler:self.skipTest('C++ compiler unavailable')
  with tempfile.TemporaryDirectory() as folder:
   binary=Path(folder)/'check'
   result=subprocess.run([compiler,'-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/transition_controller_start_check.cpp'),'-o',str(binary)],text=True,capture_output=True,timeout=30)
   self.assertEqual(result.returncode,0,result.stdout+result.stderr)
   with gzip.open(ROOT/'tests/fixtures/transition_controller_start_jazzy.txt.gz','rt') as f:data=f.read()
   result=subprocess.run([str(binary)],input=data,text=True,capture_output=True,timeout=10)
   self.assertEqual(result.returncode,0,result.stdout+result.stderr)
 def test_generated_motion_and_stopping_sweep_preserve_dual_grid_clearance(self):
  compiler=shutil.which('c++')
  if not compiler:self.skipTest('C++ compiler unavailable')
  with tempfile.TemporaryDirectory() as folder:
   binary=Path(folder)/'check'
   compile=subprocess.run([compiler,'-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/command_sweep_check.cpp'),'-o',str(binary)],text=True,capture_output=True,timeout=30)
   self.assertEqual(compile.returncode,0,compile.stdout+compile.stderr)
   result=subprocess.run([str(binary)],text=True,capture_output=True,timeout=10)
   self.assertEqual(result.returncode,0,result.stdout+result.stderr)

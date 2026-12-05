"""Synthetic ledger checks; recorded native geometry is tested separately."""
import subprocess,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
class TransitionBudgetTests(unittest.TestCase):
 def test_shared_episode_never_renews_on_goal_replacement_and_requires_fresh_evidence(self):
  with tempfile.TemporaryDirectory() as d:
   exe=Path(d)/'check'
   r=subprocess.run(['c++','-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/transition_budget_check.cpp'),'-o',str(exe)],capture_output=True,text=True)
   self.assertEqual(r.returncode,0,r.stdout+r.stderr)
   r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stdout+r.stderr)

class RecordedRemainingBudgetTests(unittest.TestCase):
 def test_recorded_remaining_allowance_filters_out_nominal_only_connections(self):
  # A selector that silently uses .5 instead of .149 m must fail this test.
  import gzip,json,sys
  sys.path.insert(0,str(ROOT/'ros2_ws/src/carehome_navigation'))
  from carehome_navigation.exploration import Grid,survey
  f=json.loads(gzip.decompress((ROOT/'tests/fixtures/remaining_transition_jazzy.json.gz').read_bytes()))
  grids={k:Grid(v['width'],v['height'],v['resolution'],tuple(v['data']),tuple(v['origin'])) for k,v in f.items() if k in ('slam','master')}
  nominal=survey(grids['slam'],f['robot'],master=grids['master'],tracking_allowance=.1,goal_tolerance=.2)
  bounded=survey(grids['slam'],f['robot'],master=grids['master'],tracking_allowance=.1,goal_tolerance=.2,remaining_transition_m=f['remaining_transition_m'])
  # Frontier stand-offs only; the one look-in added for two narrow targets is not a connection count.
  self.assertEqual(len([g for g in nominal.goals if not g.look_in]),183)
  self.assertLessEqual(len(bounded.goals),len(nominal.goals))
  stopped=survey(grids['slam'],f['robot'],master=grids['master'],tracking_allowance=.1,goal_tolerance=.2,remaining_transition_m=.001)
  self.assertEqual(stopped.goals,())

class RecordedConnectorTests(unittest.TestCase):
 def test_complete_reserved_detour_exists_inside_recorded_remaining_allowance(self):
  # Break caught: searching only NavFn's raw points misses an observed safe exit.
  import gzip,json
  f=json.loads(gzip.decompress((ROOT/'tests/fixtures/remaining_transition_jazzy.json.gz').read_bytes()))
  parts=[]
  for name in ('slam','master'):
   g=f[name];parts.extend([g['width'],g['height'],g['resolution'],*g['origin'],*g['data']])
  parts.extend([*f['robot'],f['remaining_transition_m'],len(f['historical_raw_path']),*(v for p in f['historical_raw_path'] for v in p)])
  with tempfile.TemporaryDirectory() as d:
   exe=Path(d)/'check';fixture=Path(d)/'input.txt';fixture.write_text(' '.join(map(str,parts)))
   r=subprocess.run(['c++','-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/path_connection_check.cpp'),'-o',str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
   r=subprocess.run([str(exe),str(fixture)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stdout+r.stderr)

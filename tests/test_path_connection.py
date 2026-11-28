"""Pure native geometry with synthetic and stopped-recording inputs; no ROS outcomes."""
import gzip,json,subprocess,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
class PathConnectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory();cls.exe=str(Path(cls.temp.name)/'check')
        r=subprocess.run(['c++','-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/path_connection_check.cpp'),'-o',cls.exe],capture_output=True,text=True)
        if r.returncode:cls.temp.cleanup();raise AssertionError(r.stderr)
    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()
    def test_constructed_path_preserves_sweep_endpoint_and_distance_constraints(self):
        r=subprocess.run([self.exe],capture_output=True,text=True,timeout=10);self.assertEqual(r.returncode,0,r.stdout+r.stderr)
    def test_recorded_quantized_start_and_shared_connections(self):
        fixture=json.loads(gzip.decompress((ROOT/'tests/fixtures/connector_admission_jazzy.json.gz').read_bytes()))
        for case in fixture['cases']:
            parts=[]
            for name in ('slam','master'):
                g=case[name];parts.extend([g['width'],g['height'],g['resolution'],*g['origin'],*g['data']])
            parts.extend([*case['robot'],case['budget'],len(case['path']),*(v for p in case['path'] for v in p)])
            p=Path(self.temp.name)/'recorded.txt';p.write_text(' '.join(map(str,parts)))
            r=subprocess.run([self.exe,str(p)],capture_output=True,text=True,timeout=10);self.assertEqual(r.returncode,0,f"{case['stamp']}: "+r.stdout+r.stderr)
if __name__=='__main__':unittest.main()

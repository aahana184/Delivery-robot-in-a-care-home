"""Native SLAM library regression with synthetic scans, not real navigation evidence."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ENABLED=sys.platform=='linux' and importlib.util.find_spec('ament_index_python') is not None


@unittest.skipUnless(ENABLED,'requires Jazzy and built patched SLAM Toolbox')
class NativeKartoNoReturnTests(unittest.TestCase):
    def test_no_return_rays_clear_without_matching_features_or_occupied_endpoints(self):
        self.check_native('karto_no_return_check.cpp')

    def test_nonfinite_rays_never_enter_reference_or_active_matching(self):
        self.check_native('karto_matching_check.cpp')

    def check_native(self, filename):
        from ament_index_python.packages import get_package_prefix
        prefix=Path(get_package_prefix('slam_toolbox'))
        source=Path(__file__).with_name(filename)
        with tempfile.TemporaryDirectory() as directory:
            executable=Path(directory)/'karto-check'
            ros_includes=['-I'+str(p) for p in Path('/opt/ros/jazzy/include').iterdir() if p.is_dir()]
            command=['g++','-std=c++17',str(source),'-o',str(executable),
                     '-I'+str(prefix/'include'),'-I/opt/ros/jazzy/include','-I/usr/include/eigen3',
                     '-L'+str(prefix/'lib'),'-Wl,-rpath,'+str(prefix/'lib'),
                     '-lkartoSlamToolbox','-lboost_system','-lboost_serialization','-ltbb',*ros_includes]
            compiled=subprocess.run(command,capture_output=True,text=True,timeout=60)
            self.assertEqual(compiled.returncode,0,compiled.stdout+compiled.stderr)
            result=subprocess.run([str(executable)],capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)

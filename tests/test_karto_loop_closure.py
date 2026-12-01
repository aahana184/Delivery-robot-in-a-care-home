"""Recorded sensor replay against the native mapper; not Gazebo/navigation evidence."""
import csv,gzip,importlib.util,json,math,os,subprocess,sys,tempfile,unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
ENABLED=sys.platform=='linux' and importlib.util.find_spec('ament_index_python') is not None

@unittest.skipUnless(ENABLED,'requires Jazzy and the built pinned SLAM Toolbox')
class NativeLoopClosureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory()
        directory = Path(cls.temporary.name)
        source=Path(__file__).with_name('karto_loop_closure_check.cpp')
        (directory/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.16)
project(loop_regression)
find_package(ament_cmake REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization system)
find_package(TBB REQUIRED)
find_library(SMAPPER_LIB toolbox_common HINTS "${slam_toolbox_DIR}/../../../lib" REQUIRED)
find_library(KARTO_LIB kartoSlamToolbox HINTS "${slam_toolbox_DIR}/../../../lib" REQUIRED)
add_executable(loop_probe "'''+str(source)+'''")
target_compile_features(loop_probe PRIVATE cxx_std_17)
ament_target_dependencies(loop_probe slam_toolbox rclcpp rclcpp_lifecycle pluginlib)
target_link_libraries(loop_probe ${SMAPPER_LIB} ${KARTO_LIB} Boost::serialization Boost::system TBB::tbb)
''')
        try:
            for command in (['cmake','-S',str(directory),'-B',str(directory/'build')],
                            ['cmake','--build',str(directory/'build'),'-j2']):
                result=subprocess.run(command,capture_output=True,text=True,timeout=90)
                if result.returncode:
                    raise RuntimeError(result.stdout+result.stderr)
        except Exception:
            cls.temporary.cleanup()
            raise
        cls.executable = directory/'build/loop_probe'

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    def replay(self, fixture_name, controls, minimum_scans=100, shared_overrides=()):
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary);fixture=directory/'scans.txt'
            fixture.write_bytes(gzip.decompress((ROOT/'tests/fixtures'/fixture_name).read_bytes()))
            config=ROOT/'ros2_ws/src/carehome_simulation/config/slam.yaml'
            runs={}
            for label,overrides in (('control',controls),('production',[])):
                output=directory/(label+'.csv')
                command=[str(self.executable),str(fixture),str(output),'wrapper-filtered',
                         '--ros-args','--params-file',str(config),*shared_overrides,*overrides]
                result=subprocess.run(command,env=dict(os.environ,ROS_DOMAIN_ID='98'),capture_output=True,text=True,timeout=30)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                with output.open() as stream:runs[label]=list(csv.DictReader(stream))
            self.assertGreater(len(runs['control']),minimum_scans,'fixture did not exercise mapping')
            self.assertEqual(len(runs['production']),len(runs['control']),
                             'comparison processed different input scans')
            return runs['control'], runs['production']

    def test_corridor_matching_does_not_accumulate_backward_tracking_bias(self):
        # Truth is an offline oracle only: the executable receives scan/odom alone.
        oracle=json.loads((ROOT/'tests/fixtures/slam_corridor_tracking_jazzy.json').read_text())
        control,actual=self.replay('slam_corridor_tracking_jazzy.txt.gz',[
            '-p','distance_variance_penalty:=0.5'],minimum_scans=40)
        def errors(rows):
            return [math.dist([float(row['map_x']),float(row['map_y'])],
                              oracle['expected_map_base_xy'][row['stamp']]) for row in rows]
        self.assertGreater(max(errors(control)),.20,'control lost the recorded tracking defect')
        self.assertLess(max(errors(actual)),.08,'corridor matching still accumulates backward bias')
        # The matching correction remains active, rather than replacing SLAM with odometry.
        self.assertGreater(max(float(row['current_correction_m']) for row in actual),.005)

    def assert_rejected_without_disabling_loops(self, actual):
        self.assertLess(max(float(r['current_correction_m']) for r in actual),.2,
                        'production accepted the ambiguous corridor closure')
        self.assertLess(max(float(r['max_history_change_m']) for r in actual),.1,
                        'production distorted historical map poses')
        self.assertGreaterEqual(int(actual[-1]['closures']),1,
                                'loop closure was disabled instead of rejecting ambiguity')

    def test_ambiguous_recorded_closure_is_rejected_but_constrained_closure_remains(self):
        # Recreate the original permissive configuration, including its search window.
        control,actual=self.replay('slam_loop_alias_jazzy.txt.gz',[
            '-p','loop_match_maximum_variance_coarse:=3.0',
            '-p','loop_search_space_dimension:=8.0'])
        self.assertGreater(max(float(r['current_correction_m']) for r in control),2.,
                           'negative control no longer reproduces the recorded discontinuity')
        self.assert_rejected_without_disabling_loops(actual)

    def test_confident_wrong_room_closure_is_rejected_without_disabling_valid_loop(self):
        # Freeze the historical distance weight so this still isolates the window.
        # The stronger current weight also prevents this recorded alias; that must
        # not silently remove the window regression's negative control.
        control,actual=self.replay('slam_repeated_room_alias_jazzy.txt.gz',[
            '-p','loop_search_space_dimension:=8.0'],
            shared_overrides=['-p','distance_variance_penalty:=0.5'])
        self.assertGreater(max(float(r['current_correction_m']) for r in control),3.,
                           'control no longer reproduces the wrong-room closure')
        self.assert_rejected_without_disabling_loops(actual)
        _,combined=self.replay('slam_repeated_room_alias_jazzy.txt.gz',[
            '-p','distance_variance_penalty:=0.5'])
        self.assert_rejected_without_disabling_loops(combined)

"""Exploration BT routing and native clearance regressions; not mission evidence."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(sys.platform == 'linux' and importlib.util.find_spec('rclpy'),
                     'requires built Jazzy messages')
class ExplorationPathGuardRoutingTests(unittest.TestCase):
    def test_exploration_goal_cannot_use_the_unvalidated_delivery_tree(self):
        from rclpy.time import Time
        from carehome_navigation.mission_node import MissionNode
        node = SimpleNamespace(
            runner=SimpleNamespace(destinations=SimpleNamespace(poses={
                'frontier': SimpleNamespace(x=1., y=2., yaw=0.)})),
            exploration_behavior_tree='/runtime/guarded-exploration.xml',
            revision=1, health=SimpleNamespace(observations={'map': (10., 0.)}),
            _event=lambda *args: None,
            get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10)))
        goal = MissionNode._make_goal(node, SimpleNamespace(
            destination_id='frontier', request_id='r', attempt_id='a'))
        self.assertEqual(goal.behavior_tree, node.exploration_behavior_tree,
                         'exploration still executes unchecked returned endpoints')

    def test_rendered_clearance_uses_actual_controller_tolerance(self):
        from carehome_navigation.mission_node import write_exploration_tree
        with tempfile.TemporaryDirectory() as directory:
            path = write_exploration_tree(directory, .22, .13)
            tree = ET.parse(path)
            guard = tree.find('.//ReactiveSequence/ExplorationPathClear')
            self.assertEqual(float(guard.attrib['clearance']), .22)
            self.assertEqual(float(guard.attrib['stop_tolerance']), .13)
            planning=tree.find('.//ExplorationPlanClear')
            self.assertEqual(planning.attrib['validated_path'],'{validated_path}')
            self.assertEqual(guard.attrib['path'],'{validated_path}')
            self.assertEqual(tree.find('.//FollowPath').attrib['path'],'{validated_path}')
            sequence = tree.find('.//ReactiveSequence')
            self.assertEqual([c.tag for c in sequence], ['ExplorationPlanClear', 'ExplorationPathClear', 'FollowPath'])
            self.assertFalse(tree.findall('.//RecoveryNode'),
                             'unsafe path failure must not trigger unvalidated recovery motion')
            for invalid in (-1., float('inf'), float('nan')):
                with self.assertRaises(ValueError):
                    write_exploration_tree(directory, .22, invalid)

    def test_planning_allowance_is_separate_and_does_not_double_count_stopping(self):
        from carehome_navigation.mission_node import write_exploration_tree
        with tempfile.TemporaryDirectory() as directory:
            tree = ET.parse(write_exploration_tree(directory, .22, .2, .1))
            planning = tree.find('.//ReactiveSequence/ExplorationPlanClear')
            self.assertIsNotNone(planning, 'returned paths have no tracking allowance')
            self.assertAlmostEqual(float(planning.attrib['clearance']), .22)
            self.assertAlmostEqual(float(planning.attrib['tracking_allowance']), .1)
            self.assertAlmostEqual(float(planning.attrib['stop_tolerance']), .2)
            self.assertAlmostEqual(float(planning.attrib['transition_max']), .5)
            execution = tree.find('.//ReactiveSequence/ExplorationPathClear')
            self.assertEqual(float(execution.attrib['clearance']), .22)
            self.assertEqual(float(execution.attrib['stop_tolerance']), .2)
            for invalid in (-.1, float('nan'), float('inf')):
                with self.assertRaises(ValueError):
                    write_exploration_tree(directory, .22, .2, invalid)


class NativeClearanceGeometryTests(unittest.TestCase):
    def test_exact_geometry_handles_shifted_endpoints_maps_and_swept_paths(self):
        compiler = shutil.which('c++')
        if not compiler:
            self.skipTest('C++17 compiler unavailable')
        with tempfile.TemporaryDirectory() as directory:
            executable = str(Path(directory)/'check')
            result = subprocess.run([compiler, '-std=c++17', '-O2', '-I',
                str(ROOT/'ros2_ws/src/carehome_navigation/include'),
                str(ROOT/'tests/path_clearance_check.cpp'), '-o', executable],
                capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([executable], capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)


@unittest.skipUnless(sys.platform == 'linux' and importlib.util.find_spec('rclpy'),
                     'requires built Jazzy BT plugin')
class NativePathGuardStateTests(unittest.TestCase):
    def test_robot_only_correction_and_unpublished_costmap_change_stop_execution(self):
        import os
        from ament_index_python.packages import get_package_prefix
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.16)
project(guard_regression)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
add_executable(check "'''+str(ROOT/'tests/path_guard_bt_check.cpp')+'''")
target_compile_features(check PRIVATE cxx_std_17)
ament_target_dependencies(check rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs)
''')
            for command in (['cmake','-S',directory,'-B',str(folder/'build')],
                            ['cmake','--build',str(folder/'build'),'-j2']):
                result=subprocess.run(command,capture_output=True,text=True,timeout=60)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            library=Path(get_package_prefix('carehome_navigation'))/'lib/libcarehome_exploration_path_guard_bt_node.so'
            controls=Path(get_package_prefix('nav2_behavior_tree'))/'lib'
            result=subprocess.run([str(folder/'build/check'),str(library),
                str(controls/'libnav2_pipeline_sequence_bt_node.so'),
                str(controls/'libnav2_rate_controller_bt_node.so')],
                env=dict(os.environ,ROS_DOMAIN_ID='95',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
                capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__ == '__main__':
    unittest.main()

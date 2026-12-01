"""Native synthetic ROS/BT checks; not physical navigation evidence."""
import importlib.util,os,subprocess,sys,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'requires built Jazzy transition BT')
class StartTransitionBTTests(unittest.TestCase):
    def test_no_replan_budget_reset_and_no_unsafe_or_obstructed_follow(self):
        from ament_index_python.packages import get_package_prefix
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.16)
project(start_transition_test)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(carehome_interfaces REQUIRED)
add_executable(check "'''+str(ROOT/'tests/start_transition_bt_check.cpp')+'''")
target_compile_features(check PRIVATE cxx_std_17)
ament_target_dependencies(check rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs tf2_msgs carehome_interfaces)
''')
            for cmd in (['cmake','-S',d,'-B',str(p/'build')],['cmake','--build',str(p/'build'),'-j2']):
                r=subprocess.run(cmd,capture_output=True,text=True,timeout=60)
                self.assertEqual(r.returncode,0,r.stdout+r.stderr)
            lib=Path(get_package_prefix('carehome_navigation'))/'lib'
            authority_log=(p/'authority.log').open('w')
            authority=subprocess.Popen([str(lib/'carehome_navigation/exploration_path_check')],
                env=dict(os.environ,ROS_DOMAIN_ID='153',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
                stdout=authority_log,stderr=subprocess.STDOUT)
            try:
                r=subprocess.run([str(p/'build/check'),str(lib/'libcarehome_exploration_plan_bt_node.so'),
                              str(lib/'libcarehome_exploration_path_guard_bt_node.so')],
                env=dict(os.environ,ROS_DOMAIN_ID='153',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
                capture_output=True,text=True,timeout=15)
            finally:
                authority.terminate();authority.wait(timeout=5);authority_log.close()
            self.assertEqual(r.returncode,0,r.stdout+r.stderr+(p/'authority.log').read_text())

if __name__=='__main__':unittest.main()

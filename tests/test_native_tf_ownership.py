"""Jazzy transport regression with synthetic TF publishers; no navigation evidence."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.health import NavigationHealth
ENABLED=sys.platform=='linux' and importlib.util.find_spec('rclpy') is not None


@unittest.skipUnless(ENABLED, 'requires built Jazzy container and C++ TF observer')
class NativeTfOwnershipTests(unittest.TestCase):
    def test_two_real_publisher_gids_are_reported_and_rejected(self):
        import json
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import QoSProfile, DurabilityPolicy
        previous=os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID']=os.environ.get('CAREHOME_TF_TEST_DOMAIN_ID','93')
        process=None
        rclpy.init()
        node=rclpy.create_node('tf_authority_transport_test')
        health=NavigationHealth()
        records=[]
        qos=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def record(message):
            data=json.loads(message.data)
            records.append(data)
            health.observe_tf_record(data)
        node.create_subscription(String,'mission/tf_ownership',record,qos)
        first=node.create_publisher(TFMessage,'/tf',10)
        second=node.create_publisher(TFMessage,'/tf',10)
        transform=TransformStamped()
        transform.header.frame_id='map'
        transform.child_frame_id='odom'
        transform.transform.rotation.w=1.0
        with tempfile.TemporaryFile(mode='w+') as output:
            try:
                process=subprocess.Popen(['ros2','run','carehome_simulation','tf_ownership_probe',
                                          '--ros-args','-p','publish_records:=true'],
                                         stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                deadline=time.monotonic()+8
                while len(health.authorities)<2 and time.monotonic()<deadline:
                    transform.header.stamp=node.get_clock().now().to_msg()
                    first.publish(TFMessage(transforms=[transform]))
                    second.publish(TFMessage(transforms=[transform]))
                    rclpy.spin_once(node,timeout_sec=.1)
                output.seek(0)
                self.assertEqual(len(health.authorities),2,output.read())
                self.assertIn('multiple',health.fault)
                self.assertTrue(all(len(r['gid']) in (32,48) for r in records))
            finally:
                if process and process.poll() is None:
                    os.killpg(process.pid,signal.SIGINT)
                    try:process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
                node.destroy_node();rclpy.try_shutdown()
                if previous is None:os.environ.pop('ROS_DOMAIN_ID',None)
                else:os.environ['ROS_DOMAIN_ID']=previous

    def test_observer_exit_after_authorization_stops_its_launch_peers(self):
        import json
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import QoSProfile,DurabilityPolicy
        previous=os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID']=os.environ.get('CAREHOME_TF_TEST_DOMAIN_ID','93')
        rclpy.init();node=rclpy.create_node('tf_observer_loss_test')
        records=[]
        node.create_subscription(String,'mission/tf_ownership',lambda m:records.append(json.loads(m.data)),
                                 QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher=node.create_publisher(TFMessage,'/tf',10)
        transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='odom'
        transform.transform.rotation.w=1.0
        launch_file=Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation/launch/mission.launch.py'
        code='''import importlib.util,sys
from launch import LaunchDescription,LaunchService
from launch.actions import RegisterEventHandler,ExecuteProcess
from launch_ros.actions import Node
spec=importlib.util.spec_from_file_location('mission_launch',sys.argv[1])
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
actions=module.generate_launch_description().entities
selected=[a for a in actions if isinstance(a,RegisterEventHandler) or
          (isinstance(a,Node) and a.node_executable=='tf_ownership_probe')]
selected.append(ExecuteProcess(cmd=[sys.executable,'-c','import time; time.sleep(60)']))
service=LaunchService();service.include_launch_description(LaunchDescription(selected))
sys.exit(service.run())
'''
        process=None
        with tempfile.TemporaryFile(mode='w+') as output:
            try:
                process=subprocess.Popen([sys.executable,'-c',code,str(launch_file)],
                                         stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                deadline=time.monotonic()+8
                while not records and time.monotonic()<deadline:
                    transform.header.stamp=node.get_clock().now().to_msg()
                    publisher.publish(TFMessage(transforms=[transform]))
                    rclpy.spin_once(node,timeout_sec=.1)
                output.seek(0)
                self.assertTrue(records,output.read())
                children=Path(f'/proc/{process.pid}/task/{process.pid}/children').read_text().split()
                observer=[int(pid) for pid in children if 'tf_ownership_probe' in
                          Path(f'/proc/{pid}/cmdline').read_bytes().decode()]
                self.assertEqual(len(observer),1)
                os.kill(observer[0],signal.SIGINT)
                try:process.wait(timeout=4)
                except subprocess.TimeoutExpired:self.fail('observer exited but launch peer kept running')
            finally:
                if process and process.poll() is None:
                    os.killpg(process.pid,signal.SIGINT)
                    try:process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL);process.wait()
                node.destroy_node();rclpy.try_shutdown()
                if previous is None:os.environ.pop('ROS_DOMAIN_ID',None)
                else:os.environ['ROS_DOMAIN_ID']=previous

    def test_observer_exit_during_shutdown_does_not_emit_a_second_shutdown(self):
        from types import SimpleNamespace
        launch_file=Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation/launch/mission.launch.py'
        spec=importlib.util.spec_from_file_location('mission_launch_shutdown_test',launch_file)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertEqual(module.stop_with_tf_observer(None,SimpleNamespace(is_shutdown=True)),[])

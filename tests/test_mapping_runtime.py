"""Opt-in native ROS check: RUN_MAPPING_INTEGRATION=1 python3 -m unittest tests.test_mapping_runtime -v."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

REPO=Path(__file__).resolve().parents[1]
ENABLED=(sys.platform=='linux' and os.environ.get('RUN_MAPPING_INTEGRATION')=='1'
         and importlib.util.find_spec('rclpy') is not None)


@unittest.skipUnless(ENABLED,'opt-in mapping integration requires the built Jazzy container')
class MappingInterruptionTests(unittest.TestCase):
    def test_sigterm_during_motion_sends_zero_before_ros_shutdown(self):
        import rclpy
        from geometry_msgs.msg import Twist
        domain=os.environ.get('CAREHOME_MAPPING_INTERRUPT_DOMAIN_ID','89')
        previous=os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID']=domain
        environment=dict(os.environ,CAREHOME_MAPPING_TEST_DOMAIN_ID=domain)
        node=None
        with tempfile.TemporaryFile(mode='w+') as output:
            process=subprocess.Popen([sys.executable,'simulation/verify_mapping.py'],cwd=REPO,
                                     env=environment,stdout=output,stderr=subprocess.STDOUT,
                                     start_new_session=True)
            try:
                deadline=time.monotonic()+60
                while True:
                    output.seek(0);text=output.read()
                    if '"phase": "initial"' in text:break
                    if process.poll() is not None or time.monotonic()>deadline:
                        self.fail('mapping did not reach its initial checkpoint: '+text)
                    time.sleep(.1)
                # Join after the verifier's empty-domain preflight.
                rclpy.init();node=rclpy.create_node('mapping_interrupt_monitor');seen=[]
                node.create_subscription(Twist,'/cmd_vel',lambda m:seen.append((m.linear.x,m.angular.z)),10)
                deadline=time.monotonic()+10
                while (.1,0.0) not in seen:
                    self.assertLess(time.monotonic(),deadline,'no bounded motion command observed')
                    rclpy.spin_once(node,timeout_sec=.05)
                groups=[int(value) for value in Path(f'/proc/{process.pid}/task/{process.pid}/children').read_text().split()]
                seen.clear();process.send_signal(signal.SIGTERM)
                deadline=time.monotonic()+25
                while process.poll() is None:
                    self.assertLess(time.monotonic(),deadline,'interrupted mapping did not stop')
                    rclpy.spin_once(node,timeout_sec=.05)
                output.seek(0)
                self.assertEqual(process.returncode,143,output.read())
                self.assertTrue(seen,'no explicit command arrived after interruption')
                self.assertEqual(seen[-1],(0.0,0.0),'last command after interruption was not zero')
                for group in groups:
                    with self.assertRaises(ProcessLookupError):os.killpg(group,0)
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:process.wait(timeout=20)
                    except subprocess.TimeoutExpired:process.kill();process.wait()
                if node:node.destroy_node();rclpy.try_shutdown()
                if previous is None:os.environ.pop('ROS_DOMAIN_ID',None)
                else:os.environ['ROS_DOMAIN_ID']=previous

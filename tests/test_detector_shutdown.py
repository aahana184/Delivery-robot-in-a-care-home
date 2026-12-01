"""Actual Jazzy process/signals under synthetic DDS traffic; no blockage evidence."""
import importlib.util,os,signal,subprocess,sys,tempfile,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'requires Jazzy ROS process')
class DetectorShutdownTests(unittest.TestCase):
 def test_signal_during_subscription_traffic_finishes_before_context_shutdown(self):
  import rclpy
  from carehome_interfaces.msg import DecisionEvent
  from rclpy.context import Context
  from rclpy.executors import SingleThreadedExecutor
  from rclpy.qos import QoSProfile,DurabilityPolicy
  context=Context();rclpy.init(context=context,domain_id=164)
  node=rclpy.create_node('detector_signal_traffic',context=context);executor=SingleThreadedExecutor(context=context);executor.add_node(node)
  publisher=node.create_publisher(DecisionEvent,'delivery/events',QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  try:
   for sig in (signal.SIGTERM,signal.SIGINT):
    with self.subTest(signal=sig),tempfile.TemporaryFile(mode='w+') as log:
     env=dict(os.environ,ROS_DOMAIN_ID='164',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',PYTHONPATH=str(ROOT/'ros2_ws/src/carehome_navigation')+os.pathsep+os.environ.get('PYTHONPATH',''))
     p=subprocess.Popen([sys.executable,'-c','from carehome_navigation.blockage_detector_node import main;main()'],env=env,stdout=log,stderr=subprocess.STDOUT)
     try:
      until=time.monotonic()+8
      while not publisher.get_subscription_count() and time.monotonic()<until:executor.spin_once(timeout_sec=.02)
      self.assertTrue(publisher.get_subscription_count(),'detector did not subscribe')
      until=time.monotonic()+.3
      while time.monotonic()<until:publisher.publish(DecisionEvent());executor.spin_once(timeout_sec=.001)
      p.send_signal(sig);deadline=time.monotonic()+3
      while p.poll() is None and time.monotonic()<deadline:publisher.publish(DecisionEvent());executor.spin_once(timeout_sec=.002)
      self.assertIsNotNone(p.poll(),'signal did not stop detector within3s')
      log.seek(0);output=log.read();self.assertEqual(p.returncode,0,output);self.assertNotIn('Traceback',output);self.assertNotIn('context is invalid',output)
     finally:
      if p.poll() is None:p.kill();p.wait(timeout=3)
  finally:executor.remove_node(node);executor.shutdown();node.destroy_node();context.try_shutdown()

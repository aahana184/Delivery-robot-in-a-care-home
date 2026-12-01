"""Real SLAM node, recorded sensor input and synthetic clock; NOT Gazebo proof."""
import base64
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

ROOT=Path(__file__).resolve().parents[1]


@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                     'requires built Jazzy SLAM overlay')
class SlamBootstrapRegression(unittest.TestCase):
    def check_stationary_bootstrap(self,count):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        from rosgraph_msgs.msg import Clock
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from tf2_msgs.msg import TFMessage
        from sensor_msgs.msg import LaserScan
        from lifecycle_msgs.srv import GetState
        import yaml
        params=yaml.safe_load((ROOT/'ros2_ws/src/carehome_simulation/config/slam.yaml').read_text())['slam_toolbox']['ros__parameters']
        self.assertEqual(params['minimum_travel_distance'],.1)
        self.assertEqual(params['minimum_travel_heading'],.1)
        fixture=(ROOT/'tests/fixtures/custom_stationary_startup_jazzy.json.gz').read_bytes()
        source=json.loads(gzip.decompress(fixture))
        self.assertFalse(source['navigation_or_ground_truth_input'])
        self.assertEqual(set(r['topic'] for r in source['records']),{'/scan','/tf','/tf_static'})
        # Keep this replay separate from other native checks and recent DDS
        # service instances. The explicit override remains available to CI.
        domain=int(os.environ.get('CAREHOME_SLAM_ROTATION_TEST_DOMAIN',135+os.getpid()%10))
        context=Context();rclpy.init(context=context,domain_id=domain)
        node=Node('slam_bootstrap_replay',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        clock=node.create_publisher(Clock,'/clock',10)
        publishers={'/scan':node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data),
                    '/tf':node.create_publisher(TFMessage,'/tf',100),
                    '/tf_static':node.create_publisher(TFMessage,'/tf_static',
                        QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))}
        poses=[];maps=[]
        node.create_subscription(PoseWithCovarianceStamped,'/pose',poses.append,100)
        node.create_subscription(OccupancyGrid,'/map',maps.append,100)
        lifecycle=node.create_client(GetState,'/slam_toolbox/get_state')
        env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        def spin(seconds=.05):
            end=time.monotonic()+seconds
            while time.monotonic()<end:executor.spin_once(timeout_sec=.005)
        def until(condition,budget=12):
            end=time.monotonic()+budget
            while not condition():
                self.assertLess(time.monotonic(),end,'SLAM replay startup timed out in domain '+str(domain))
                spin()
        with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryFile(mode='w+') as log:
            config=Path(directory)/'slam.yaml'
            params['startup_scan_count']=count
            config.write_text(yaml.safe_dump({'slam_toolbox':{'ros__parameters':params}}))
            proc=subprocess.Popen(['ros2','launch','slam_toolbox','online_async_launch.py',
                'slam_params_file:='+str(config),
                'use_sim_time:=true','autostart:=true','use_lifecycle_manager:=false'],
                env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                until(lifecycle.service_is_ready)
                active=False
                for _ in range(30):
                    f=lifecycle.call_async(GetState.Request());until(f.done)
                    if f.result().current_state.id==3:active=True;break
                    spin(.1)
                self.assertTrue(active)
                until(lambda:publishers['/scan'].get_subscription_count()>0)
                spin(.3)
                beginning=time.monotonic()
                odom_positions=[];odom_headings=[]
                for record in source['records']:
                    # Pace the same recorded inputs at2x; no mapper-output TF.
                    due=beginning+record['time']/2.
                    while time.monotonic()<due:spin(.005)
                    t=record['time'];message=Clock();message.clock.sec=int(t)
                    message.clock.nanosec=round((t-int(t))*1e9);clock.publish(message)
                    payload=deserialize_message(base64.b64decode(record['cdr_base64']),get_message(record['type']))
                    if record['topic'] in ('/tf','/tf_static'):
                        self.assertTrue(all(tr.header.frame_id!='map' and tr.child_frame_id not in ('map','odom') for tr in payload.transforms))
                        for tr in payload.transforms:
                            if tr.header.frame_id=='odom' and tr.child_frame_id=='base_footprint':
                                import math
                                odom_positions.append((tr.transform.translation.x,tr.transform.translation.y))
                                q=tr.transform.rotation
                                odom_headings.append(math.atan2(2*q.w*q.z,1-2*q.z*q.z))
                    publishers[record['topic']].publish(payload)
                    executor.spin_once(timeout_sec=0.)
                message=Clock();message.clock.sec=5;clock.publish(message);spin(1.5)
                self.assertLess(max(math.dist(p,odom_positions[0]) for p in odom_positions),.001)
                self.assertLess(max(odom_headings)-min(odom_headings),.001)
                self.assertEqual(len(poses),count,'bounded initial evidence admission; accepted scan stamps='+
                    repr([p.header.stamp.sec+p.header.stamp.nanosec/1e9 for p in poses]))
                self.assertTrue(maps)
                from carehome_navigation.exploration import Grid
                m=maps[-1];o=m.info.origin
                grid=Grid(m.info.width,m.info.height,m.info.resolution,tuple(m.data),
                    (o.position.x,o.position.y,2*math.atan2(o.orientation.z,o.orientation.w)))
                if count>1:
                    self.assertTrue(grid.clear(poses[-1].pose.pose.position.x,
                        poses[-1].pose.pose.position.y,.62),'stationary batch did not establish endpoint clearance')
                    self.assertGreater(sum(v==0 for v in m.data),3000)
                self.assertGreater(sum(v>20 for v in m.data),50)
                self.assertGreater(sum(v<0 for v in m.data),100)
            finally:
                # The leader can exit before its child. Reconcile the process
                # group, and always tear ROS down even if termination fails.
                alive=True
                try:
                    for sig,budget in ((signal.SIGINT,6),(signal.SIGTERM,3),(signal.SIGKILL,3)):
                        try:os.killpg(proc.pid,sig)
                        except ProcessLookupError:alive=False;break
                        end=time.monotonic()+budget
                        while time.monotonic()<end:
                            proc.poll()  # reap the leader, including a zombie
                            try:os.killpg(proc.pid,0)
                            except ProcessLookupError:alive=False;break
                            time.sleep(.02)
                        if not alive:break
                    if proc.poll() is None:proc.wait(timeout=1)
                finally:
                    executor.remove_node(node)
                    try:node.destroy_node()
                    finally:
                        try:executor.shutdown()
                        finally:context.try_shutdown()
                self.assertFalse(alive,'SLAM replay process group did not stop')


    def test_stationary_recording_bootstraps_three_scans_then_stops_admitting(self):
        self.check_stationary_bootstrap(3)

    def test_one_scan_setting_preserves_original_stationary_gate(self):
        self.check_stationary_bootstrap(1)


if __name__=='__main__':unittest.main()

"""Fresh sensor-only SLAM check with a guarded, bounded care_home motion fixture.

Run inside the sourced Jazzy container. No geometry parsing, ground truth, map
loading, teleportation, navigation goals or autonomous exploration are used.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from carehome_simulation.mapping_checks import occupancy_stats, scan_clearance, alignment_score, tf_owners
from carehome_simulation.robots import motion_interlocks, robot_profile


_interrupt_signal = None


def interrupted(signum, frame):
    # Raising inside rclpy's pybind11 take_message can replace SystemExit with
    # RuntimeError. Defer it until execution returns to Python, with ROS alive.
    global _interrupt_signal
    _interrupt_signal = signum


def spin_once(node, **kwargs):
    global _interrupt_signal
    rclpy.spin_once(node, **kwargs)
    if _interrupt_signal is not None:
        signum, _interrupt_signal = _interrupt_signal, None
        raise SystemExit(128 + signum)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def stop_group(process):
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
        try:
            if sig==signal.SIGINT: os.kill(process.pid,sig)
            else: os.killpg(process.pid,sig)
        except ProcessLookupError:
            pass
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            process.poll()
            try: os.killpg(process.pid,0)
            except ProcessLookupError:
                process.wait(); return
            time.sleep(.1)
    raise RuntimeError('mapping process group did not stop')


class MappingProbe(Node):
    def __init__(self,process,ownership_file,observer,visual=False):
        super().__init__('mapping_verification',parameter_overrides=[
            Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.process=process
        self.visual=visual
        # Default robot, or CAREHOME_ROBOT: 0.55 m / 0.35 m for the TurtleBot3 Burger.
        self.drive_clearance,self.turn_clearance=motion_interlocks(robot_profile())
        self.ownership_file=ownership_file
        self.observer=observer
        self.scan=self.odom=self.grid=None
        self.sim_time=0.0
        self.scan_wall=self.odom_wall=0.0
        self.last_command=0.0
        self.reports=[]
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,self)
        self.command_pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(LaserScan,'/scan',self._scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self._odom,10)
        self.create_subscription(Clock,'/clock',self._clock_message,qos_profile_sensor_data)
        durable=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/map',self._map,durable)

    def _scan(self,m):
        self.scan=m; self.scan_wall=time.monotonic()

    def _odom(self,m):
        self.odom=m; self.odom_wall=time.monotonic()

    def _clock_message(self,m):
        self.sim_time=m.clock.sec+m.clock.nanosec/1e9

    def _map(self,m):
        self.grid=m

    def command(self,linear=0.0,angular=0.0):
        message=Twist(); message.linear.x=float(linear); message.angular.z=float(angular)
        self.command_pub.publish(message)

    def wait(self,condition,*,limit=50,command=(0.0,0.0),moving=False):
        deadline=time.monotonic()+limit
        while not condition():
            if not rclpy.ok() or self.process.poll() is not None or self.observer.poll() is not None:
                raise RuntimeError('ROS/mapping launch exited during verification')
            if time.monotonic()>deadline:
                raise RuntimeError('bounded mapping wait exceeded its deadline')
            if moving:
                self.guard(turning=command[1]!=0)
            if time.monotonic()-self.last_command>=.1:
                self.command(*command); self.last_command=time.monotonic()
            spin_once(self,timeout_sec=.03)

    def guard(self,turning=False):
        if (self.scan is None or self.odom is None
                or time.monotonic()-min(self.scan_wall,self.odom_wall)>2):
            self.command(); raise RuntimeError('motion stopped: stale/missing sensor or odometry')
        position=self.odom.pose.pose.position
        rotation=self.odom.pose.pose.orientation
        if not all(math.isfinite(value) for value in
                   (position.x,position.y,rotation.x,rotation.y,rotation.z,rotation.w)):
            self.command(); raise RuntimeError('motion stopped: nonfinite wheel odometry')
        odom_stamp=self.odom.header.stamp.sec+self.odom.header.stamp.nanosec/1e9
        if not -.1 <= self.sim_time-odom_stamp <= .6:
            self.command(); raise RuntimeError('motion stopped: odometry is not current simulation time')
        stamp=self.scan.header.stamp.sec+self.scan.header.stamp.nanosec/1e9
        if not -.1 <= self.sim_time-stamp <= .6:
            self.command(); raise RuntimeError('motion stopped: scan is not current simulation time')
        clearance=scan_clearance(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
                                 self.scan.range_min,self.scan.range_max,turning=turning)
        if clearance < (self.turn_clearance if turning else self.drive_clearance):
            self.command(); raise RuntimeError('motion stopped by LiDAR clearance interlock')

    def settle(self,seconds=2):
        start=self.sim_time
        self.wait(lambda:self.sim_time-start>=seconds,limit=30)

    def stats(self):
        grid=self.grid
        return occupancy_stats(grid.data,grid.info.width,grid.info.height,grid.info.resolution)

    def ready(self):
        self.wait(lambda:self.scan is not None and self.odom is not None and self.sim_time>1
                  and self.grid is not None and self.grid.info.width>0
                  and self.stats()['free_cells']>100 and self.stats()['occupied_cells']>20)
        self.settle(2)
        if self.scan.header.frame_id!='base_scan' or self.odom.header.frame_id!='odom' or self.odom.child_frame_id!='base_footprint':
            raise RuntimeError('sensor/odometry frame contract changed')
        if self.grid.header.frame_id!='map': raise RuntimeError('map frame contract changed')
        client=AsyncParameterClient(self,'/slam_toolbox')
        self.wait(client.services_are_ready)
        names=['use_sim_time','mode','scan_topic','map_frame','odom_frame','base_frame','map_file_name']
        future=client.get_parameters(names); self.wait(future.done)
        values=future.result().values
        parameters={name:(value.bool_value if value.type==1 else value.string_value)
                    for name,value in zip(names,values)}
        expected={'use_sim_time':True,'mode':'mapping','scan_topic':'/scan','map_frame':'map',
                  'odom_frame':'odom','base_frame':'base_footprint','map_file_name':''}
        if parameters!=expected: raise RuntimeError('unexpected SLAM inputs/reload configuration: '+repr(parameters))
        subscriptions=self.get_subscriber_names_and_types_by_node('slam_toolbox','/')
        if '/scan' not in dict(subscriptions) or any('ground_truth' in topic for topic,_ in subscriptions):
            raise RuntimeError('SLAM subscription contract violated')
        publishers=self.get_publishers_info_by_topic('/map')
        if len(publishers)!=1 or publishers[0].node_name!='slam_toolbox':
            raise RuntimeError('SLAM must be the sole map publisher')
        nodes={name for name,_ in self.get_node_names_and_namespaces()}
        if 'amcl' in nodes: raise RuntimeError('competing localisation node detected')
        print(json.dumps({'slam_parameters':parameters,'slam_subscriptions':subscriptions}),flush=True)

    def checkpoint(self,label):
        self.settle(2)
        scan=self.scan
        stamp=Time.from_msg(scan.header.stamp)
        self.wait(lambda:self.buffer.can_transform('map','base_scan',stamp),limit=5)
        transform=self.buffer.lookup_transform('map','base_scan',stamp).transform
        odom=self.odom
        odom_stamp=Time.from_msg(odom.header.stamp)
        self.wait(lambda:self.buffer.can_transform('odom','base_footprint',odom_stamp),limit=5)
        wheel=self.buffer.lookup_transform('odom','base_footprint',odom_stamp).transform
        p=odom.pose.pose.position
        if math.hypot(wheel.translation.x-p.x,wheel.translation.y-p.y)>.01:
            raise RuntimeError('robot TF does not match wheel odometry at its timestamp')
        endpoints=self.get_publishers_info_by_topic('/tf')+self.get_publishers_info_by_topic('/tf_static')
        by_gid={bytes(e.endpoint_gid).hex():e.node_name for e in endpoints}
        records=[json.loads(line) for line in self.ownership_file.read_text().splitlines()
                 if line.startswith('{')]
        owners=tf_owners(records,by_gid,{
            ('map','odom'):'slam_toolbox', ('odom','base_footprint'):'ros_gz_bridge',
            ('base_footprint','base_link'):'robot_state_publisher',
            ('base_link','base_scan'):'robot_state_publisher'})
        theta=yaw(transform.rotation)
        points=[]
        for i,r in enumerate(scan.ranges):
            if scan.range_min<r<scan.range_max-.05:
                angle=theta+scan.angle_min+i*scan.angle_increment
                points.append((transform.translation.x+r*math.cos(angle),
                               transform.translation.y+r*math.sin(angle)))
        if len(points)<50: raise RuntimeError('too few wall returns for map alignment')
        grid=self.grid
        score=alignment_score(grid.data,grid.info.width,grid.info.height,grid.info.resolution,
                              grid.info.origin.position.x,grid.info.origin.position.y,points)
        if score < .65: raise RuntimeError(f'poor scan/map alignment: {score:.3f}')
        result={'phase':label,**self.stats(),'scan_alignment_fraction_15cm':score,
                'finite_endpoints':len(points),'sim_time_s':self.sim_time,'tf_owners_by_publisher_gid':owners}
        self.reports.append(result); print(json.dumps(result),flush=True)
        if self.visual:
            self.capture(label)
        return result

    def capture(self,label):
        from PIL import ImageGrab
        ImageGrab.grab(xdisplay=':99').save(Path('simulation/outputs')/('mapping_'+label+'.png'))

    def drive(self,metres,label):
        start=self.odom.pose.pose.position
        point=(start.x,start.y)
        start_sim=self.sim_time
        angle=yaw(self.odom.pose.pose.orientation)
        captured=False
        def complete():
            nonlocal captured
            p=self.odom.pose.pose.position
            moved=math.hypot(p.x-point[0],p.y-point[1])
            if self.sim_time-start_sim>metres/.1+8: raise RuntimeError('motion simulation-time limit exceeded')
            delta=yaw(self.odom.pose.pose.orientation)-angle
            if abs(math.atan2(math.sin(delta),math.cos(delta)))>.05:
                raise RuntimeError('straight-motion heading drift exceeded clearance allowance')
            if self.visual and not captured and moved>metres/2:
                self.capture(label+'_moving'); captured=True
            return moved>=metres
        self.wait(complete,limit=180,command=(.1,0),moving=True)
        self.command(); self.settle(1)
        print(json.dumps({'bounded_drive':label,'odometry_distance_m':metres,'speed_m_s':.1}),flush=True)

    def turn(self,angle):
        initial=yaw(self.odom.pose.pose.orientation)
        start=self.sim_time
        def complete():
            if self.sim_time-start>abs(angle)/.25+5:
                raise RuntimeError('turn simulation-time limit exceeded')
            delta=yaw(self.odom.pose.pose.orientation)-initial
            return abs(math.atan2(math.sin(delta),math.cos(delta)))>=abs(angle)
        self.wait(complete,limit=60,command=(0,math.copysign(.25,angle)),moving=True)
        self.command(); self.settle(1)

    def stop(self):
        for _ in range(5):
            self.command(); spin_once(self,timeout_sec=.05)


def run_session(logs,move,visual=False):
    os.environ['GZ_PARTITION']='mapping-check-'+uuid.uuid4().hex
    # Keep ROS valid until the finally block has delivered the explicit stop.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    preflight=rclpy.create_node('mapping_domain_check')
    deadline=time.monotonic()+2
    while time.monotonic()<deadline: spin_once(preflight,timeout_sec=.1)
    others=[name for name,_ in preflight.get_node_names_and_namespaces() if name!=preflight.get_name()]
    preflight.destroy_node()
    if others:
        rclpy.shutdown(); raise RuntimeError('test domain occupied: '+repr(others))
    label='mapping' if move else 'fresh_restart'
    probe=None
    ownership_file=logs/(label+'-tf.jsonl')
    with (logs/(label+'.log')).open('w') as output, ownership_file.open('w') as tf_output:
        process=subprocess.Popen(['ros2','launch','carehome_simulation','mapping.launch.py',
                                  'world:=care_home','robot:='+robot_profile()['name'],
                                  'gui:=false','rviz:='+str(visual).lower()],
                                 stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        observer=subprocess.Popen(['ros2','run','carehome_simulation','tf_ownership_probe',
                                   '--ros-args','-p','use_sim_time:=true'],
                                  stdout=tf_output,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            probe=MappingProbe(process,ownership_file,observer,visual)
            probe.ready()
            initial=probe.checkpoint('initial' if move else 'fresh_restart')
            if move:
                probe.drive(3.1,'nurse_exit')
                probe.turn(math.pi/2)
                probe.drive(4,'corridor')
                probe.checkpoint('corridor')
                probe.turn(-math.pi/2)
                probe.drive(2.2,'room_2_entry')
                final=probe.checkpoint('room_2')
                if final['known_cells'] < initial['known_cells']*1.25+200:
                    raise RuntimeError('new observations did not expand known map sufficiently')
            return probe.reports
        except BaseException:
            print((logs/(label+'.log')).read_text(),flush=True)
            raise
        finally:
            try:
                if probe:
                    probe.stop(); probe.destroy_node()
            finally:
                try: stop_group(process)
                finally:
                    stop_group(observer); rclpy.try_shutdown()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rviz',action='store_true',help='show RViz and capture visual checkpoints')
    args=parser.parse_args()
    os.environ['ROS_DOMAIN_ID']=os.environ.get('CAREHOME_MAPPING_TEST_DOMAIN_ID','86')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    Path('simulation/outputs').mkdir(exist_ok=True)
    logs=Path(tempfile.mkdtemp(prefix='mapping-check.',dir='ros2_ws/log'))
    signal.signal(signal.SIGINT,interrupted); signal.signal(signal.SIGTERM,interrupted)
    first=run_session(logs,True,args.rviz)
    fresh=run_session(logs,False)
    if (fresh[0]['known_cells']>first[0]['known_cells']*1.4
            or fresh[0]['known_cells']>first[-1]['known_cells']*.8):
        raise RuntimeError('fresh session appears to have reloaded an expanded map')
    summary={'passed':True,'mode':'sensor-based SLAM; bounded motion, not exploration',
             'mapping':first,'fresh_restart':fresh}
    (logs/'result.json').write_text(json.dumps(summary,indent=2)+'\n')
    print('Sensor mapping verification passed; logs:',logs,flush=True)


if __name__=='__main__':
    main()

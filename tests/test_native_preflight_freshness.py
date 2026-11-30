"""Actual native authority on retimed recorded grids and synthetic ROS clocks/TF.
No Gazebo movement, navigation submissions or delivery success are claimed.
"""
import gzip,importlib.util,json,math,os,subprocess,sys,tempfile,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/carehome_navigation'))
@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'requires built Jazzy native authority')
class NativeFreshnessProtocolTests(unittest.TestCase):
 def test_transient_recovery_bounded_staleness_and_real_ledger_discontinuity(self):
  import rclpy
  from rclpy.context import Context
  from rclpy.executors import SingleThreadedExecutor
  from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
  from nav_msgs.msg import OccupancyGrid,Odometry
  from nav2_msgs.msg import Costmap
  from nav2_msgs.srv import GetCostmap
  from geometry_msgs.msg import TransformStamped
  from tf2_msgs.msg import TFMessage
  from std_msgs.msg import String
  from carehome_interfaces.srv import CheckExplorationPath
  from carehome_navigation.preflight import CandidatePreflight
  from ament_index_python.packages import get_package_prefix
  c=next(v for v in json.loads(gzip.decompress((ROOT/'tests/fixtures/transition_admission_jazzy.json.gz').read_bytes()))['cases'] if v['name']=='accepted-straight-escape')
  context=Context();rclpy.init(context=context,domain_id=165);node=rclpy.create_node('native_freshness_protocol',context=context);ex=SingleThreadedExecutor(context=context);ex.add_node(node)
  maps=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));odoms=node.create_publisher(Odometry,'/odom',qos_profile_sensor_data);tfs=node.create_publisher(TFMessage,'/tf',100)
  snapshots=[];node.create_subscription(String,'/mission/transition_state',lambda m:snapshots.append(json.loads(m.data)),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  mode={'tf':True,'backward':False};events=[]
  def origin(p,g):p.position.x,p.position.y=g['origin'][:2];p.orientation.z=math.sin(g['origin'][2]/2);p.orientation.w=math.cos(g['origin'][2]/2)
  def emit():
   stamp=node.get_clock().now().to_msg();g=c['slam'];m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=stamp;m.info.width=g['width'];m.info.height=g['height'];m.info.resolution=g['resolution'];origin(m.info.origin,g);m.data=g['data'];maps.publish(m)
   o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_footprint';o.header.stamp=stamp;o.pose.pose.orientation.w=1.
   if mode['backward']:o.header.stamp=node.get_clock().now().__sub__(rclpy.duration.Duration(seconds=.5)).to_msg();mode['backward']=False
   odoms.publish(o)
   b=TransformStamped();b.header.frame_id='odom';b.child_frame_id='base_footprint';b.header.stamp=stamp;b.transform.rotation.w=1.;transforms=[b]
   if mode['tf']:
    a=TransformStamped();a.header.frame_id='map';a.child_frame_id='odom';a.header.stamp=stamp;a.transform.translation.x,a.transform.translation.y=c['robot'];a.transform.rotation.z=math.sin(c.get('yaw',0.)/2);a.transform.rotation.w=math.cos(c.get('yaw',0.)/2);transforms.append(a)
   tfs.publish(TFMessage(transforms=transforms))
  def costmap(req,response):
   g=c['master'];m=Costmap();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg();m.metadata.size_x=g['width'];m.metadata.size_y=g['height'];m.metadata.resolution=g['resolution'];origin(m.metadata.origin,g);m.data=[255 if v<0 else 254 if v>20 else 0 for v in g['data']];response.map=m;return response
  node.create_service(GetCostmap,'/global_costmap/get_costmap',costmap);node.create_timer(.02,emit)
  def wait(predicate,bound=5.):
   until=time.monotonic()+bound
   while time.monotonic()<until:
    ex.spin_once(timeout_sec=.005)
    if predicate():return
   self.fail('protocol wait exceeded bound')
  def request(path=None):
   r=CheckExplorationPath.Request();r.clearance=.22;r.tracking_allowance=.1;r.stop_tolerance=.2;r.transition_limit=.5
   if path is not None:r.path=path
   return r
  with tempfile.TemporaryDirectory() as folder, tempfile.TemporaryFile(mode='w+') as log:
   exe=Path(get_package_prefix('carehome_navigation'))/'lib/carehome_navigation/exploration_path_check'
   process=subprocess.Popen([str(exe)],env=dict(os.environ,ROS_DOMAIN_ID='165',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),stdout=log,stderr=subprocess.STDOUT)
   try:
    client=node.create_client(CheckExplorationPath,'/mission/check_exploration_path');wait(client.service_is_ready)
    def query():
     f=client.call_async(request());wait(f.done);return f.result()
    until=time.monotonic()+5;first=query()
    while not(first.valid and first.accepted) and time.monotonic()<until:first=query()
    self.assertTrue(first.valid and first.accepted,first.reason);self.assertFalse(first.full_reserve);episode=first.episode;remaining=first.remaining;epoch=first.epoch
    mode['tf']=False;until=time.monotonic()+.4;wait(lambda:time.monotonic()>=until)
    stale=query();self.assertFalse(stale.valid);self.assertTrue(stale.reason.startswith('EVIDENCE_UNAVAILABLE:'),stale.reason)
    mode['tf']=True;until=time.monotonic()+.2;wait(lambda:time.monotonic()>=until)
    recovered=query();self.assertTrue(recovered.valid and recovered.accepted,recovered.reason);self.assertEqual((recovered.episode,recovered.remaining,recovered.epoch),(episode,remaining,epoch))
    mode['tf']=False;until=time.monotonic()+.4;wait(lambda:time.monotonic()>=until)
    gate=CandidatePreflight(client,request,None,None,lambda:None,lambda kind,d:events.append(dict(event=kind,**d)))
    began=time.monotonic();error=None
    while time.monotonic()-began<6.:
     ex.spin_once(timeout_sec=.01)
     try:self.assertIsNone(gate.state(node.get_clock().now().nanoseconds/1e9,time.monotonic()))
     except RuntimeError as exc:error=str(exc);break
    self.assertIn('evidence',error or '');self.assertIn('5',error or '');self.assertEqual(gate.work,0)
    mode['tf']=True;until=time.monotonic()+.2;wait(lambda:time.monotonic()>=until)
    self.assertTrue(query().valid)
    mode['backward']=True;until=time.monotonic()+.2;wait(lambda:time.monotonic()>=until)
    invalid=query();self.assertFalse(invalid.valid);self.assertTrue(invalid.reason.startswith('LEDGER_INVALID:'),invalid.reason)
    wait(lambda:any(v['reason'].startswith('LEDGER_INVALID:') for v in snapshots))
    evidence=[v for v in snapshots if v['reason'].startswith('EVIDENCE_UNAVAILABLE:') and v['stage']=='evidence_freshness'];self.assertTrue(evidence);self.assertTrue(all(v['ledger_before']==v['ledger_after'] for v in evidence))
    tf_rejections=[v for v in evidence if 'TF stamp not fresh' in v['reason']]
    self.assertTrue(tf_rejections)
    self.assertTrue(all(v['stamp']-v['tf_stamp']>.2 and
                        v['map_received_age_s']<=5. and v['limits']['tf_s']==.2
                        for v in tf_rejections))
    output=os.environ.get('NATIVE_FRESHNESS_TEST_OUTPUT')
    if output:Path(output).write_text(json.dumps(dict(scope=__doc__,events=events,native_snapshots=snapshots,episode=episode,remaining=remaining,epoch=epoch,persistent_wait_error=error),indent=2)+'\n')
   finally:
    process.terminate();process.wait(timeout=5);ex.remove_node(node);ex.shutdown();node.destroy_node();context.try_shutdown()

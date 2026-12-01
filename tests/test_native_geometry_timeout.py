"""Actual Jazzy native RPC on recorded grids/paths and synthetic TF/costmap.
This is recorded-input protocol evidence, not Gazebo motion or delivery.
"""
import gzip,importlib.util,json,math,os,subprocess,sys,tempfile,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'requires built Jazzy native authority')
class NativeGeometryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  import rclpy
  from rclpy.context import Context
  from rclpy.executors import SingleThreadedExecutor
  from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
  from nav_msgs.msg import OccupancyGrid,Odometry
  from nav2_msgs.msg import Costmap
  from nav2_msgs.srv import GetCostmap
  from geometry_msgs.msg import TransformStamped,PoseStamped
  from tf2_msgs.msg import TFMessage
  from std_msgs.msg import String
  from carehome_interfaces.srv import CheckExplorationPath
  from ament_index_python.packages import get_package_prefix
  slow=json.loads(gzip.decompress((ROOT/'tests/fixtures/native_geometry_slow_jazzy.json.gz').read_bytes()))
  cases=json.loads(gzip.decompress((ROOT/'tests/fixtures/transition_admission_jazzy.json.gz').read_bytes()))['cases'];good=next(c for c in cases if c['name']=='accepted-straight-escape');bad=next(c for c in cases if c['name']=='historical-0.223977')
  current=[slow];context=Context();rclpy.init(context=context,domain_id=166);node=rclpy.create_node('native_geometry_replay',context=context);ex=SingleThreadedExecutor(context=context);ex.add_node(node)
  cls.addClassCleanup(context.try_shutdown);cls.addClassCleanup(node.destroy_node);cls.addClassCleanup(ex.shutdown)
  maps=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));odoms=node.create_publisher(Odometry,'/odom',qos_profile_sensor_data);tfs=node.create_publisher(TFMessage,'/tf',100)
  cls.snapshots=[];node.create_subscription(String,'/mission/transition_state',lambda m:cls.snapshots.append(json.loads(m.data)),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  def origin(p,g):p.position.x,p.position.y=g['origin'][:2];p.orientation.z=math.sin(g['origin'][2]/2);p.orientation.w=math.cos(g['origin'][2]/2)
  def emit():
   c=current[0];stamp=node.get_clock().now().to_msg();g=c['slam'];m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=stamp;m.info.width=g['width'];m.info.height=g['height'];m.info.resolution=g['resolution'];origin(m.info.origin,g);m.data=g['data'];maps.publish(m)
   o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_footprint';o.header.stamp=stamp;o.pose.pose.orientation.w=1.;odoms.publish(o)
   a=TransformStamped();a.header.frame_id='map';a.child_frame_id='odom';a.header.stamp=stamp;a.transform.translation.x,a.transform.translation.y=c['robot'];a.transform.rotation.z=math.sin(c.get('yaw',0.)/2);a.transform.rotation.w=math.cos(c.get('yaw',0.)/2)
   b=TransformStamped();b.header.frame_id='odom';b.child_frame_id='base_footprint';b.header.stamp=stamp;b.transform.rotation.w=1.;tfs.publish(TFMessage(transforms=[a,b]))
  def costmap(req,response):
   g=current[0]['master'];m=Costmap();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg();m.metadata.size_x=g['width'];m.metadata.size_y=g['height'];m.metadata.resolution=g['resolution'];origin(m.metadata.origin,g);m.data=[255 if v<0 else 254 if v>20 else 0 for v in g['data']];response.map=m;return response
  node.create_service(GetCostmap,'/global_costmap/get_costmap',costmap);node.create_timer(.02,emit)
  temp=tempfile.TemporaryDirectory();cls.addClassCleanup(temp.cleanup);log=open(Path(temp.name)/'native.log','w');cls.addClassCleanup(log.close)
  exe=Path(get_package_prefix('carehome_navigation'))/'lib/carehome_navigation/exploration_path_check';process=subprocess.Popen([str(exe)],env=dict(os.environ,ROS_DOMAIN_ID='166',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),stdout=log,stderr=subprocess.STDOUT)
  def stop():
   if process.poll() is None:process.terminate()
   process.wait(timeout=6)
  cls.addClassCleanup(stop)
  def wait(predicate,bound=5.):
   end=time.monotonic()+bound
   while time.monotonic()<end:
    ex.spin_once(timeout_sec=.005)
    if predicate():return
   raise RuntimeError('native geometry replay wait exceeded bound')
  client=node.create_client(CheckExplorationPath,'/mission/check_exploration_path');wait(client.service_is_ready)
  cls.results={}
  for name,c,path in [('slow119',slow,slow['raw_path']),('admissible',good,good['path']),('unsafe',bad,bad['path']),('authority_after_failures',slow,[])]:
   current[0]=c;until=time.monotonic()+.3;wait(lambda:time.monotonic()>=until)
   req=CheckExplorationPath.Request();req.clearance=.22;req.tracking_allowance=.1;req.stop_tolerance=.2;req.transition_limit=.5
   req.path.header.frame_id='map';req.path.header.stamp=node.get_clock().now().to_msg()
   for x,y in path:
    p=PoseStamped();p.header=req.path.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;req.path.poses.append(p)
   began=time.monotonic();f=client.call_async(req);wait(f.done,5.);r=f.result();cls.results[name]=dict(valid=r.valid,accepted=r.accepted,reason=r.reason,elapsed_s=time.monotonic()-began,epoch=r.epoch,remaining=r.remaining)
  until=time.monotonic()+.1;wait(lambda:time.monotonic()>=until)
  dest=os.environ.get('NATIVE_GEOMETRY_TEST_OUTPUT')
  if dest:Path(dest).write_text(json.dumps(dict(scope=__doc__,results=cls.results,snapshots=cls.snapshots),indent=2)+'\n')
 def test_recorded_slow_call_finishes_rejected_inside_existing_client_bound(self):
  r=self.results['slow119'];self.assertTrue(r['valid']);self.assertFalse(r['accepted']);self.assertEqual(r['reason'],'remaining path clearance');self.assertLess(r['elapsed_s'],5.)
 def test_admissible_and_unsafe_cases_remain_distinct(self):
  self.assertTrue(self.results['admissible']['accepted']);self.assertFalse(self.results['unsafe']['accepted'])
 def test_bad_candidate_does_not_corrupt_or_block_authority(self):
  r=self.results['authority_after_failures'];self.assertTrue(r['valid'] and r['accepted']);self.assertEqual(r['epoch'],self.results['slow119']['epoch']);self.assertLess(r['elapsed_s'],1.)

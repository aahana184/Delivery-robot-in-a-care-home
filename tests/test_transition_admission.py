"""Shared admission contracts on recorded grids; NOT new Gazebo evidence.

Selection and the installed native authority consume the same stopping
contract. Frozen-input protocol checks are separate from live Gazebo evidence.
"""
import gzip,importlib.util,json,math,os,shutil,subprocess,sys,tempfile,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.exploration import Grid,survey

@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                     'requires built Jazzy native authority; recorded replay only')
class TransitionAdmissionContractTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  import rclpy
  from rclpy.context import Context
  from rclpy.executors import SingleThreadedExecutor
  from rclpy.node import Node
  from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
  from nav_msgs.msg import OccupancyGrid,Odometry
  from nav2_msgs.msg import Costmap
  from nav2_msgs.srv import GetCostmap
  from tf2_msgs.msg import TFMessage
  from geometry_msgs.msg import TransformStamped,PoseStamped
  from carehome_interfaces.srv import CheckExplorationPath
  from ament_index_python.packages import get_package_prefix
  cls.folder=tempfile.TemporaryDirectory();cls.addClassCleanup(cls.folder.cleanup);folder=Path(cls.folder.name)
  cls.cases={v['name']:v for v in json.loads(gzip.decompress((ROOT/'tests/fixtures/transition_admission_jazzy.json.gz').read_bytes()))['cases']}
  compiler=shutil.which('c++')
  if not compiler:raise unittest.SkipTest('C++ compiler unavailable')
  exe=folder/'check';r=subprocess.run([compiler,'-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),str(ROOT/'tests/transition_admission_contract.cpp'),'-o',str(exe)],capture_output=True,text=True,timeout=40)
  if r.returncode:raise RuntimeError(r.stdout+r.stderr)
  cls.native={};cls.views={}
  for name,c in cls.cases.items():
   parts=[];grids={}
   for key in ('slam','master'):
    g=c[key];parts.extend([g['width'],g['height'],g['resolution'],*g['origin'],*g['data']]);grids[key]=Grid(g['width'],g['height'],g['resolution'],tuple(g['data']),tuple(g['origin']))
   parts.extend([*c['robot'],c['remaining'],len(c['path']),*(v for p in c['path'] for v in p)])
   r=subprocess.run([str(exe)],input=' '.join(map(str,parts)),text=True,capture_output=True,timeout=20)
   if r.returncode:raise RuntimeError(r.stdout+r.stderr)
   cls.native[name]=json.loads(r.stdout)
   cls.views[name]=survey(grids['slam'],c['robot'],master=grids['master'],clearance=.22,tracking_allowance=.1,goal_tolerance=.2,remaining_transition_m=c['remaining'])
  # Retimed recorded geometry on an isolated ROS domain. Actual installed C++
  # authority, recorded GetCostmap provider; no planner/action/mock goal result.
  context=Context();rclpy.init(context=context,domain_id=159);cls.addClassCleanup(context.try_shutdown)
  node=Node('recorded_admission_inputs',context=context);executor=SingleThreadedExecutor(context=context);executor.add_node(node)
  cls.addClassCleanup(node.destroy_node);cls.addClassCleanup(executor.shutdown)
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  maps=node.create_publisher(OccupancyGrid,'/map',qos);odoms=node.create_publisher(Odometry,'/odom',qos_profile_sensor_data);tfs=node.create_publisher(TFMessage,'/tf',100)
  current=[next(iter(cls.cases.values()))]
  def origin(target,g):
   target.position.x,target.position.y=g['origin'][:2];target.orientation.z=math.sin(g['origin'][2]/2);target.orientation.w=math.cos(g['origin'][2]/2)
  def emit():
   c=current[0];g=c['slam'];stamp=node.get_clock().now().to_msg()
   m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=stamp;m.info.width=g['width'];m.info.height=g['height'];m.info.resolution=g['resolution'];origin(m.info.origin,g);m.data=g['data'];maps.publish(m)
   o=Odometry();o.header.frame_id='odom';o.child_frame_id='base_footprint';o.header.stamp=stamp;o.pose.pose.orientation.w=1.;odoms.publish(o)
   a=TransformStamped();a.header.frame_id='map';a.child_frame_id='odom';a.header.stamp=stamp;a.transform.translation.x,a.transform.translation.y=c['robot'];a.transform.rotation.z=math.sin(c.get('yaw',0.)/2);a.transform.rotation.w=math.cos(c.get('yaw',0.)/2)
   b=TransformStamped();b.header.frame_id='odom';b.child_frame_id='base_footprint';b.header.stamp=stamp;b.transform.rotation.w=1.;tfs.publish(TFMessage(transforms=[a,b]))
  def costmap(_req,response):
   g=current[0]['master'];m=Costmap();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg();m.metadata.size_x=g['width'];m.metadata.size_y=g['height'];m.metadata.resolution=g['resolution'];origin(m.metadata.origin,g);m.data=[255 if v<0 else 254 if v>20 else 0 for v in g['data']];response.map=m;return response
  provider=node.create_service(GetCostmap,'/global_costmap/get_costmap',costmap);timer=node.create_timer(.02,emit)
  authority=Path(get_package_prefix('carehome_navigation'))/'lib/carehome_navigation/exploration_path_check'
  log=(folder/'authority.log').open('w');process=subprocess.Popen([str(authority)],env=dict(os.environ,ROS_DOMAIN_ID='159',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),stdout=log,stderr=subprocess.STDOUT)
  def stop():
   if process.poll() is None:process.terminate()
   try:process.wait(timeout=5)
   except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
   log.close()
  cls.addClassCleanup(stop)
  client=node.create_client(CheckExplorationPath,'/mission/check_exploration_path')
  def wait(predicate,seconds=5):
   end=time.monotonic()+seconds
   while time.monotonic()<end:
    executor.spin_once(timeout_sec=.01)
    if process.poll() is not None:raise RuntimeError((folder/'authority.log').read_text())
    if predicate():return
   raise RuntimeError('bounded recorded-input ROS preflight probe timed out: '+(folder/'authority.log').read_text())
  wait(client.service_is_ready);cls.responses={}
  for name,c in cls.cases.items():
   current[0]=c;until=time.monotonic()+.35;wait(lambda:time.monotonic()>=until)
   request=CheckExplorationPath.Request();request.clearance=.22;request.tracking_allowance=.1;request.stop_tolerance=.2;request.transition_limit=.5;request.path.header.frame_id='map';request.path.header.stamp=node.get_clock().now().to_msg()
   for x,y in c['path']:
    p=PoseStamped();p.header=request.path.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;request.path.poses.append(p)
   f=client.call_async(request);wait(f.done);value=f.result()
   if not value.valid or math.dist((value.robot.pose.position.x,value.robot.pose.position.y),c['robot'])>1e-6:raise RuntimeError('invalid/misaligned replay response: '+str(value))
   cls.responses[name]={'valid':value.valid,'accepted':value.accepted,'reason':value.reason,'remaining':value.remaining,'epoch':value.epoch,'stamp':value.stamp,'odom_stamp':value.odom_stamp,'stopping_allowance':value.stopping_allowance}
  from types import SimpleNamespace
  for name,c in cls.cases.items():
   grids={key:Grid(c[key]['width'],c[key]['height'],c[key]['resolution'],tuple(c[key]['data']),tuple(c[key]['origin'])) for key in ('slam','master')}
   cls.views[name]=survey(grids['slam'],c['robot'],master=grids['master'],clearance=.22,tracking_allowance=.1,goal_tolerance=.2,remaining_transition_m=c['remaining'],start_admission=SimpleNamespace(**cls.responses[name]))
  output=os.environ.get('TRANSITION_ADMISSION_TEST_OUTPUT')
  if output:Path(output).write_text(json.dumps({'scope':'retimed recorded-input ROS replay; no Gazebo, no navigation submissions','native_rpc':cls.responses,'native_geometry':cls.native,'selector_counts':{k:len(v.goals) for k,v in cls.views.items()}},indent=2)+'\n')
  # Stop native process now; class cleanups remain idempotent on test failure.
  stop()

 def test_historical_start_is_filtered_before_candidate_submission(self):
  self.assertEqual(len(self.views['historical-0.223977'].goals),0,'0.27m stopping disk fails at every possible connector start')
 def test_static_rejected_start_is_filtered_before_candidate_submission(self):
  self.assertEqual(len(self.views['final-static-stopping-reject'].goals),0,'safe endpoints cannot cure an inadmissible current footprint')
 def test_native_preflight_rejects_historical_start_before_navigation(self):
  self.assertFalse(self.responses['historical-0.223977']['accepted'])
 def test_native_preflight_rejects_static_controller_rejection_before_navigation(self):
  self.assertFalse(self.responses['final-static-stopping-reject']['accepted'])
 def test_recorded_feasible_complete_connection_passes_both_contracts(self):
  case='accepted-straight-escape';self.assertTrue(self.views[case].goals)
  self.assertTrue(self.responses[case]['accepted']);self.assertTrue(self.native[case]['controller_start_accepted']);self.assertTrue(self.native[case]['protected_connector_accepted'])

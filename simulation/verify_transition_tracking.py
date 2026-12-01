"""Short real Gazebo transition-controller regression; never a full mission.

Physical corner fixture, unchanged TurtleBot3. Controlled polyline comes from
recorded estimated navigation data; all admission uses fresh SLAM/sensors.
Ground truth is recorded only for POST-STOP evaluation. No active SQLite reads.
"""
import argparse,copy,hashlib,json,math,os,signal,subprocess,tarfile,time,xml.etree.ElementTree as ET
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--name',required=True)
p.add_argument('--mode',choices=['baseline','profile','fixed'],default='fixed')
p.add_argument('--heading',type=float,default=0.);p.add_argument('--rotate-case',type=float,default=0.)
p.add_argument('--negative',action='store_true');p.add_argument('--cancel-after',type=float,default=0.)
p.add_argument('--reassess-blocked-start',action='store_true',help='negative component: run actual policy/native reassessment without submitting navigation')
p.add_argument('--straight-prefix',action='store_true',help='different test geometry: extend the recorded first tangent as a straight escape; fresh dual-grid admission still required')
p.add_argument('--static-corner',action='store_true',help='observe the physical corner from startup; use guarded yaw-invariant Spin sensing')
p.add_argument('--skip-sensing-turn',action='store_true',help='static fixture, heading zero only; fresh360-degree lidar supplies the observed initial disk')
p.add_argument('--corner-x',type=float,default=-.98,help='physical fixture standoff only, expressed in recorded corner axes; never navigation input')
p.add_argument('--expect-rejection',action='store_true',help='tight but geometrically admitted start: controller must reject before all motion')
p.add_argument('--negative-command',action='store_true',help='test-only old-lookahead wrapper profile; must veto unsafe generated motion before publication')
p.add_argument('--cancel-after-motion',action='store_true',help='anchor cancel-after to the first real nonzero linear safety output')
p.add_argument('--output-root',type=Path,default=ROOT/'simulation/outputs/transition-controller-2026-11-29')
a=p.parse_args();os.chdir(ROOT);out=a.output_root.resolve()/a.name;out.mkdir(parents=True,exist_ok=False)
os.environ.update(ROS_DOMAIN_ID='97',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='transition-tracking-'+a.name)
import yaml,rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid,Odometry,Path as NavPath
from nav2_msgs.action import NavigateToPose,FollowPath,Spin
from nav2_msgs.srv import GetCostmap
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from lifecycle_msgs.srv import GetState
from carehome_interfaces.srv import CheckExplorationPath
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from tf2_ros import Buffer,TransformListener
from carehome_task_manager.node import durable_qos
from carehome_navigation.mission_node import grid_from_message,write_exploration_tree
from carehome_navigation.selection import master_grid
case=json.loads((ROOT/'tests/fixtures/transition_tracking_jazzy.json').read_text())
build=a.output_root.resolve()/'probe-build';build.mkdir(exist_ok=True)
(build/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(transition_tracking_probe)\n'+''.join('find_package('+n+' REQUIRED)\n' for n in ['ament_cmake','rclcpp','behaviortree_cpp','tf2_ros','nav_msgs','nav2_msgs','rclcpp_action','carehome_interfaces'])+'add_executable(probe "'+str(ROOT/'tests/transition_tracking_probe.cpp')+'")\ntarget_compile_features(probe PRIVATE cxx_std_17)\nament_target_dependencies(probe rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs rclcpp_action carehome_interfaces)\n')
with (out/'probe-build.log').open('w') as log:
 for cmd in [['cmake','-S',str(build),'-B',str(build/'build')],['cmake','--build',str(build/'build'),'-j2']]:subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,check=True)
fixture=out/'fixture';share=fixture/'share/carehome_simulation';(fixture/'share/ament_index/resource_index/packages').mkdir(parents=True);(fixture/'share/ament_index/resource_index/packages/carehome_simulation').write_text('');(share/'worlds').mkdir(parents=True)
actual=Path(get_package_share_directory('carehome_simulation'))
for name in ['launch','config','models']:(share/name).symlink_to(actual/name,target_is_directory=True)
world_tree=ET.parse(actual/'worlds/care_home.sdf');world=world_tree.getroot().find('world');robot=next(i for i in world.findall('include') if i.findtext('name')=='carehome_robot');robot_before=ET.tostring(robot)
for inc in list(world.findall('include')):
 if inc is not robot:world.remove(inc)
def box(parent,name,x,y,sx,sy,yaw=0.):
 m=ET.SubElement(parent,'model',name=name);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=f'{x-3.1} {y-4.0} .4 0 0 {yaw}'
 l=ET.SubElement(m,'link',name='body')
 for kind in ['collision','visual']:
  b=ET.SubElement(ET.SubElement(ET.SubElement(l,kind,name=kind),'geometry'),'box');ET.SubElement(b,'size').text=f'{sx} {sy} .8'
ground=ET.SubElement(world,'model',name='ground');ET.SubElement(ground,'static').text='true';link=ET.SubElement(ground,'link',name='body')
for kind in ['collision','visual']:
 plane=ET.SubElement(ET.SubElement(ET.SubElement(link,kind,name=kind),'geometry'),'plane');ET.SubElement(plane,'normal').text='0 0 1';ET.SubElement(plane,'size').text='20 20'
box(world,'west',-2.,0.,.1,5.);box(world,'east',2.5,0.,.1,5.);box(world,'north',.25,2.5,4.6,.1);box(world,'south',.25,-2.5,4.6,.1)
def physical_counter(parent):
 rx,ry,theta=case['original_robot_map'];corner_x=a.corner_x if not a.negative else -.91
 dx,dy=corner_x-.4-rx,-ry;c,s=math.cos(theta),math.sin(theta);xx,yy=c*dx+s*dy,-s*dx+c*dy
 c,s=math.cos(a.rotate_case),math.sin(a.rotate_case);xx,yy=c*xx-s*yy,s*xx+c*yy
 box(parent,'tracking_counter',xx,yy,.8,2.,-theta+a.rotate_case)
if a.static_corner:physical_counter(world)
assert ET.tostring(robot)==robot_before;world_tree.write(share/'worlds/care_home.sdf',encoding='utf-8',xml_declaration=True)
params=yaml.safe_load((ROOT/'ros2_ws/src/carehome_navigation/config/nav2_params.yaml').read_text())
if a.mode=='profile':
 controller=params['controller_server']['ros__parameters'];controller['controller_plugins'].append('TransitionProfile');controller['TransitionProfile']=copy.deepcopy(controller['FollowPath']);controller['TransitionProfile'].update(desired_linear_vel=.05,lookahead_dist=.25,rotate_to_heading_min_angle=.05)
if a.negative_command:
 controller=params['controller_server']['ros__parameters'];controller['controller_plugins'].append('TransitionReject');controller['TransitionReject']=copy.deepcopy(controller['Transition']);controller['TransitionReject'].update(lookahead_dist=.5,rotate_to_heading_min_angle=.785)
(out/'params.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
(out/'executed-harness.py').write_bytes(Path(__file__).read_bytes());(out/'world.sdf').write_bytes((share/'worlds/care_home.sdf').read_bytes())
with tarfile.open(out/'implementation.tar.gz','w:gz') as archive:
 for source in (ROOT/'ros2_ws/src/carehome_navigation').rglob('*'):
  if source.is_file() and '__pycache__' not in source.parts and ' 2' not in source.name:archive.add(source,arcname=str(source.relative_to(ROOT)))
native={}
for file in (Path(get_package_prefix('carehome_navigation'))/'lib').glob('*.so'):
 native[file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
(out/'native-library-hashes.json').write_text(json.dumps(native,indent=2)+'\n')
rclpy.init();node=Node('transition_tracking_fixture',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer(node=node);listener=TransformListener(tf,node);maps=[];scans=[];odom=[];checks=[];statuses=[];commands=[]
node.create_subscription(OccupancyGrid,'/map',maps.append,durable_qos());node.create_subscription(Odometry,'/odom',odom.append,qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
node.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data);node.create_subscription(String,'/mission/path_validation',lambda m:checks.append(json.loads(m.data)),durable_qos(100));node.create_subscription(GoalStatusArray,'/follow_path/_action/status',statuses.append,durable_qos(10));node.create_subscription(Twist,'/cmd_vel',lambda m:commands.append((node.get_clock().now().nanoseconds/1e9,m.linear.x,m.angular.z)),20)
events=node.create_publisher(String,'/transition_tracking/events',durable_qos(100));stream=(out/'observer.jsonl').open('w')
def record(kind,data):
 row={'ros_s':node.get_clock().now().nanoseconds/1e9,'event':kind,'details':data};stream.write(json.dumps(row)+'\n');stream.flush();events.publish(String(data=json.dumps(row)));return row
cost=node.create_client(GetCostmap,'/global_costmap/get_costmap');preflight=node.create_client(CheckExplorationPath,'/mission/check_exploration_path');nav=ActionClient(node,NavigateToPose,'navigate_to_pose')
launch=bag=probe=None;launchlog=(out/'launch.log').open('w');baglog=(out/'bag.log').open('w');probelog=None;report={'mode':a.mode,'controlled_recorded_relative_polyline':True,'mock_results':False,'robot_include_unchanged':True};handle=result=None
def wait(predicate,budget=15):
 until=time.monotonic()+budget
 while time.monotonic()<until:
  rclpy.spin_once(node,timeout_sec=.02)
  if bag and bag.poll() is not None:raise RuntimeError('recorder exited')
  if launch and launch.poll() is not None:raise RuntimeError('launch exited')
  if predicate():return
 raise TimeoutError('bounded component check')
def grids():
 f=cost.call_async(GetCostmap.Request());wait(f.done);return grid_from_message(maps[-1]),master_grid(f.result().map),f.result().map
def position():
 t=tf.lookup_transform('map','base_footprint',Time()).transform;return (t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w))
topics=['/clock','/scan','/map','/odom','/tf','/tf_static','/simulation/ground_truth','/cmd_vel_nav','/cmd_vel_smoothed','/cmd_vel','/mission/path_validation','/mission/path_validation_costmap','/mission/validated_path','/mission/preflight_path','/mission/preflight_costmap','/mission/transition_state','/global_costmap/costmap_raw','/global_costmap/costmap_raw_updates','/local_costmap/costmap_raw','/local_costmap/published_footprint','/lookahead_point','/received_global_plan','/is_rotating_to_heading','/follow_path/_action/status','/follow_path/_action/feedback','/navigate_to_pose/_action/status','/transition_tracking/events','/transition_controller/events','/transition_controller/costmap']
command=['ros2','launch','carehome_navigation','navigation.launch.py','world:=care_home','robot:=turtlebot3_burger','gui:=false','rviz:=false','allow_unknown:=false','allow_topic_goals:=false','params_file:='+str(out/'params.yaml')]
(out/'invocation.json').write_text(json.dumps({'argv':command,'mode':a.mode,'heading':a.heading,'rotate_case':a.rotate_case,'negative':a.negative,'cancel_after':a.cancel_after,'topics':topics,'ground_truth':'recorder only; offline evaluation','input':'recorded estimated path, rigidly expressed in live SLAM frame; independent native preflight/guards','not_full_mission':True},indent=2)+'\n')
code=1
try:
 end=time.monotonic()+1.
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
 assert not [n for n,ns in node.get_node_names_and_namespaces() if n!='transition_tracking_fixture'],'occupied domain97'
 clean=subprocess.run(['fastdds','shm','clean'],text=True,capture_output=True,timeout=10);(out/'transport-cleanup-before.log').write_text(clean.stdout+clean.stderr)
 bag=subprocess.Popen(['ros2','bag','record','--use-sim-time','--include-hidden-topics','--storage','sqlite3','-o',str(out/'bag'),*topics],stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True);(out/'recorder-pid').write_text(str(bag.pid))
 launch=subprocess.Popen(command,env=dict(os.environ,AMENT_PREFIX_PATH=str(fixture)+os.pathsep+os.environ['AMENT_PREFIX_PATH']),stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True)
 wait(lambda:maps and scans and odom and nav.server_is_ready() and cost.service_is_ready() and preflight.service_is_ready() and tf.can_transform('map','base_footprint',Time()),65)
 life=node.create_client(GetState,'/bt_navigator/get_state');wait(life.service_is_ready)
 for _ in range(30):
  f=life.call_async(GetState.Request());wait(f.done)
  if f.result().current_state.id==3:break
  until=time.monotonic()+.5;wait(lambda:time.monotonic()>until,2)
 assert f.result().current_state.id==3
 # Guarded in-place sensing with observed circular disk, then heading setup.
 assert not a.skip_sensing_turn or (a.static_corner and a.heading==0 and a.rotate_case==0)
 for heading in ([] if a.skip_sensing_turn else [.25 if a.static_corner else 1.2,a.heading+a.rotate_case]):
  g,m,_=grids();xy=position()
  if a.static_corner:
   assert g.clear(*xy[:2],.22) and m.clear(*xy[:2],.22),'sensing requires observed yaw-invariant execution disk'
   spin=ActionClient(node,Spin,'spin');wait(spin.server_is_ready);goal=Spin.Goal();goal.target_yaw=math.remainder(heading-xy[2],2*math.pi);goal.time_allowance.sec=20
   f=spin.send_goal_async(goal);wait(f.done);handle=f.result();assert handle.accepted;result=handle.get_result_async();deadline=time.monotonic()+22;last=0.
   while not result.done() and time.monotonic()<deadline:
    rclpy.spin_once(node,timeout_sec=.03)
    if time.monotonic()-last>.3:
     g,m,_=grids();xy=position();last=time.monotonic()
     if not(g.clear(*xy[:2],.22) and m.clear(*xy[:2],.22)):
      handle.cancel_goal_async();wait(result.done,5);raise RuntimeError('sensing disk invalidated; terminal cancellation confirmed')
   assert result.done() and result.result().status==4,'bounded sensing spin failed'
   record('setup_sensing_terminal',{'status':4,'requested_heading':heading,'action':'Spin','safety':'observed circular0.22m disk, yaw invariant; checked during action'});continue
  assert g.clear(*xy[:2],.42) and m.clear(*xy[:2],.42)
  goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg();goal.pose.pose.position.x,goal.pose.pose.position.y=xy[:2];goal.pose.pose.orientation.z=math.sin(heading/2);goal.pose.pose.orientation.w=math.cos(heading/2);goal.behavior_tree=write_exploration_tree(out,.22,.2,.1,.5)
  f=nav.send_goal_async(goal);wait(f.done);handle=f.result();assert handle.accepted;result=handle.get_result_async();wait(result.done,30);assert result.result().status==4;record('setup_sensing_terminal',{'status':4,'requested_heading':heading})
 until=time.monotonic()+1.;wait(lambda:time.monotonic()>until,2)
 # Test-fixture geometry only. It is never read to choose or certify a goal.
 sdf=ET.Element('sdf',version='1.9');physical_counter(sdf);model_text=ET.tostring(sdf,encoding='unicode');(out/'counter.sdf').write_text(model_text)
 request='sdf: '+json.dumps(model_text)+' allow_renaming: false'
 if not a.static_corner:
  creation=subprocess.run(['gz','service','-s','/world/carehome/create','--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean','--timeout','3000','--req',request],capture_output=True,text=True,timeout=5);record('physical_counter_creation',{'returncode':creation.returncode,'stdout':creation.stdout});assert creation.returncode==0 and 'data: true' in creation.stdout
 until=time.monotonic()+2.5;wait(lambda:time.monotonic()>until,4)
 g,m,cm=grids();xy=position();initial={'pose':xy,'slam_022':g.clear(*xy[:2],.22),'master_022':m.clear(*xy[:2],.22),'slam_032':g.clear(*xy[:2],.32),'master_032':m.clear(*xy[:2],.32)};record('initial',initial);report['initial']=initial
 path=NavPath();path.header.frame_id='map';path.header.stamp=node.get_clock().now().to_msg()
 from geometry_msgs.msg import PoseStamped
 c,s=math.cos(a.rotate_case),math.sin(a.rotate_case)
 points=case['path_in_initial_base_frame']
 if a.straight_prefix:
  first,second=points[:2];dx,dy=second[0]-first[0],second[1]-first[1];norm=math.hypot(dx,dy)
  points=[(dx/norm*.025*i,dy/norm*.025*i) for i in range(29)]
  record('straight_fixture_path',{'source':'recorded estimated first tangent; all points independently certified on live grids','not_historical_path':True})
 for dx,dy in points:
  q=PoseStamped();q.header=path.header;q.pose.position.x=xy[0]+c*dx-s*dy;q.pose.position.y=xy[1]+s*dx+c*dy;q.pose.orientation.w=1.;path.poses.append(q)
 # Only the historical initial curve is the regression input. Supply a fresh
 # observed stopping endpoint when a differently phased live raster needs it.
 # The first 0.5 m lookahead remains on the unchanged recorded prefix.
 endpoint=(path.poses[-1].pose.position.x,path.poses[-1].pose.position.y)
 if not(g.clear(*endpoint,.52) and m.clear(*endpoint,.52)):
  from carehome_navigation.start_transition import transition_segment
  safe=[g.world(*cell) for cell in g.eroded_cells(.52) if math.dist(g.world(*cell),endpoint)<1.0 and m.clear(*g.world(*cell),.52)]
  joined=None
  for index in range(len(path.poses)-1,-1,-1):
   point=(path.poses[index].pose.position.x,path.poses[index].pose.position.y)
   if math.dist(point,xy[:2])<.52:break
   options=[q for q in safe if all(transition_segment(grid,point,q,.32,.32) for grid in (g,m))]
   if options:joined=(index,min(options,key=lambda q:math.dist(q,endpoint)));break
  assert joined,'no observed safe stopping tail for controlled prefix'
  index,tail=joined;path.poses=path.poses[:index+1];q=PoseStamped();q.header=path.header;q.pose.position.x,q.pose.position.y=tail;q.pose.orientation.w=1.;path.poses.append(q);record('sensor_validated_tail_extension',{'original_endpoint':endpoint,'new_endpoint':tail,'unchanged_prefix_vertices':index+1,'fixture_endpoint_disk_m':.52})
 (out/'controlled-path.json').write_text(json.dumps(convert(path),indent=2)+'\n')
 req=CheckExplorationPath.Request();req.path=path;req.clearance=.22;req.tracking_allowance=.1;req.stop_tolerance=.2;req.transition_limit=.5
 f=preflight.call_async(req);wait(f.done);certificate=f.result();record('native_preflight',convert(certificate));report['preflight_accepted']=certificate.valid and certificate.accepted
 if a.negative or (a.expect_rejection and not certificate.accepted):
  assert not certificate.accepted,'negative must reject before motion'
  if a.expect_rejection:assert initial['slam_022'] and initial['master_022'] and certificate.reason.startswith('BLOCKED_START:'),'expected shared stopping-admission rejection'
  report['negative_before_motion']=True;report['scenario_ran']=True;code=0
  record('upstream_admission_rejection',{'reason':certificate.reason,'remaining':certificate.remaining,'stopping_allowance':certificate.stopping_allowance,'navigation_submissions':0})
  if a.reassess_blocked_start:
   from carehome_navigation.exploration import ExplorationPolicy,survey
   policy=ExplorationPolicy();origin=node.get_clock().now().nanoseconds/1e9;wall_limit=time.monotonic()+45.;decision=None;observed=[]
   while time.monotonic()<wall_limit:
    query=CheckExplorationPath.Request();query.clearance=.22;query.tracking_allowance=.1;query.stop_tolerance=.2;query.transition_limit=.5
    future=preflight.call_async(query);wait(future.done);state=future.result();assert state.valid,state.reason
    g,m,_=grids();point=(state.robot.pose.position.x,state.robot.pose.position.y)
    view=survey(g,point,master=m,clearance=.22,tracking_allowance=.1,goal_tolerance=.2,remaining_transition_m=state.remaining,start_admission=state)
    decision=policy.choose(view,node.get_clock().now().nanoseconds/1e9-origin,len(maps));observed.append({'remaining':state.remaining,'episode':state.episode,'epoch':state.epoch,'accepted':state.accepted,'reason':state.reason})
    if decision.status not in ('WAIT',):break
    until=time.monotonic()+.1;wait(lambda:time.monotonic()>until,1.)
   assert decision and decision.status!='WAIT','bounded component wall deadline exceeded'
   report['blocked_start_reassessment']={'status':decision.status,'reason':decision.reason,'navigation_submissions':0,'policy_attempts':policy.total_attempts,'states':observed}
   record('blocked_start_reassessment',report['blocked_start_reassessment'])
  until=time.monotonic()+3.;wait(lambda:time.monotonic()>until,4);record('post_stop',{'pose':position(),'last_odom':convert(odom[-1])})
 else:
  assert initial['slam_022'] and initial['master_022'],'fixture lacks safe initial disk'
  assert not(initial['slam_032'] and initial['master_032']),'fixture not in reserve band'
  assert certificate.accepted,'controlled escape lacks native certificate'
  lib=Path(get_package_prefix('carehome_navigation'))/'lib';baseline=a.output_root.resolve()/'baseline-libs'
  # A clean checkout can reproduce the legacy controller too: forcing the
  # unchanged FollowPath profile changes no nominal geometry or execution guard.
  # When available, retain the original checkpoint BT binaries for comparison.
  frozen=a.mode=='baseline' and all((baseline/n).is_file() for n in ('libcarehome_exploration_plan_bt_node.so','libcarehome_exploration_path_guard_bt_node.so'))
  plan_lib=(baseline if frozen else lib)/'libcarehome_exploration_plan_bt_node.so'
  guard_lib=(baseline if frozen else lib)/'libcarehome_exploration_path_guard_bt_node.so'
  report['bt_library_source']='frozen checkpoint' if frozen else 'current installed; baseline forces unchanged FollowPath' if a.mode=='baseline' else 'current installed'
  filename=out/'path.txt';controller='TransitionReject' if a.negative_command else 'FollowPath' if a.mode=='baseline' else 'TransitionProfile' if a.mode=='profile' else 'auto'
  probelog=(out/'probe.log').open('w');probe=subprocess.Popen([str(build/'build/probe'),str(plan_lib),str(guard_lib),'/opt/ros/jazzy/lib/libnav2_follow_path_action_bt_node.so',str(filename),controller,'--ros-args','-p','use_sim_time:=true'],stdout=probelog,stderr=subprocess.STDOUT,start_new_session=True)
  wait(lambda:Path(str(filename)+'.ready').exists() or probe.poll() is not None,15)
  assert probe.poll() is None,'probe initialization failed before controller submission'
  path.header.stamp=node.get_clock().now().to_msg()
  previous={bytes(s.goal_info.goal_id.uuid) for msg in statuses for s in msg.status_list};sent=node.get_clock().now().nanoseconds/1e9;record('controlled_request',{'path':convert(path),'mode':a.mode,'not_planner_output':True})
  (out/'live-input-graph.json').write_text(json.dumps({topic:{'publishers':[e.node_name for e in node.get_publishers_info_by_topic(topic)],'subscribers':[e.node_name for e in node.get_subscriptions_info_by_topic(topic)]} for topic in ['/simulation/ground_truth','/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed','/odom','/map']},indent=2)+'\n')
  filename.write_text(f'{path.header.stamp.sec} {path.header.stamp.nanosec}\n'+''.join(f'{q.pose.position.x:.17g} {q.pose.position.y:.17g}\n' for q in path.poses))
  cancelled=False;deadline=time.monotonic()+52.
  while probe.poll() is None and time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.02)
   motion_start=next((t for t,v,w in commands if t>=sent and abs(v)>.02),None) if a.cancel_after_motion else sent
   if a.cancel_after and not cancelled and motion_start is not None and node.get_clock().now().nanoseconds/1e9>=motion_start+a.cancel_after:
    active=[s for msg in statuses for s in msg.status_list if bytes(s.goal_info.goal_id.uuid) not in previous and s.status in (1,2)]
    if active:
     client=node.create_client(CancelGoal,'/follow_path/_action/cancel_goal');wait(client.service_is_ready);req=CancelGoal.Request();req.goal_info=active[-1].goal_info;f=client.call_async(req);record('cancellation_requested',convert(req));wait(f.done);record('cancellation_response',convert(f.result()));cancelled=True
  assert probe.poll() is not None,'controller did not terminate in bounded time'
  fresh=lambda:[s for msg in statuses for s in msg.status_list if bytes(s.goal_info.goal_id.uuid) not in previous]
  wait(lambda:any(s.status in (4,5,6) for s in fresh()),5)
  terminal=next(s for s in reversed(fresh()) if s.status in (4,5,6));client=node.create_client(FollowPath.Impl.GetResultService,'/follow_path/_action/get_result');wait(client.service_is_ready);req=FollowPath.Impl.GetResultService.Request();req.goal_id=terminal.goal_info.goal_id;f=client.call_async(req);wait(f.done);record('matching_terminal_result',{'uuid':[int(v) for v in req.goal_id.uuid],'status':f.result().status,'result':convert(f.result().result),'probe_exit':probe.returncode})
  report.update(scenario_ran=True,probe_exit=probe.returncode,status=f.result().status,error_code=f.result().result.error_code,cancelled=cancelled)
  # Keep recording all command/odometry samples through physical stopping.
  until=time.monotonic()+3.;wait(lambda:time.monotonic()>until,4);record('post_stop',{'pose':position(),'last_odom':convert(odom[-1])})
  report['negative_command_test']=a.negative_command or a.expect_rejection
  code=0 if (a.mode=='baseline' or report['status']==(6 if (a.negative_command or a.expect_rejection) else 5 if a.cancel_after else 4)) else 1
 report['guard_rejections']=[c for c in checks if not c['accepted']];report['final_pose']=position();report['nonzero_commands']=sum(abs(v)>1e-5 or abs(w)>1e-5 for t,v,w in commands)
except Exception as exc:report['error']=repr(exc);record('failure',{'error':repr(exc)})
finally:
 if handle and result and not result.done():handle.cancel_goal_async()
 if probe and probe.poll() is None:
  probe.send_signal(signal.SIGINT)
  try:probe.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(probe.pid,signal.SIGTERM);probe.wait(timeout=3)
 if probelog:probelog.close()
 # Launch forwards SIGINT to children; recorder remains alive through teardown.
 for proc,budget in [(launch,18),(bag,20)]:
  if proc and proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=budget)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 report.update(launch_exit=launch.returncode if launch else None,bag_exit=bag.returncode if bag else None);(out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));stream.close();launchlog.close();baglog.close();node.destroy_node();rclpy.try_shutdown()
raise SystemExit(code)

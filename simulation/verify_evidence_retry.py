"""ONE bounded live Gazebo/Nav2 component check. Never a full mission.

Injected fault: withhold ONLY the native authority's relayed real odometry.
Nav2/SLAM/collision monitoring retain original inputs. No synthetic results,
occupancy, TF, odometry values, ground truth or semantic labels are supplied.
"""
import argparse,hashlib,json,math,os,signal,subprocess,time,uuid
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir',type=Path,required=True,help='new evidence directory; existing outputs are never overwritten')
args=parser.parse_args()
P=args.output_dir.resolve();P.mkdir(parents=True,exist_ok=False)
os.chdir(ROOT)
OUT=P/'live-1';OUT.mkdir()
lock=P/'one-live-check-started.json'
with lock.open('x') as f:json.dump({'single_component_check':True,'mission':False},f)
os.environ.update(ROS_DOMAIN_ID='186',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='classification-component-final-20261130')
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from nav2_msgs.srv import GetCostmap,ManageLifecycleNodes
from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.srv import GetState,ChangeState
from lifecycle_msgs.msg import Transition
from std_msgs.msg import String
from carehome_interfaces.srv import CheckExplorationPath
from carehome_task_manager.node import durable_qos
from carehome_task_manager.nav2_bridge import Nav2Bridge
from carehome_navigation.exploration import FrontierGoal,Survey,ExplorationRunner
from carehome_navigation.preflight import CandidatePreflight
from carehome_navigation.mission_node import grid_from_message,write_exploration_tree
from carehome_navigation.selection import master_grid
from carehome_navigation.start_transition import transition_segment
from rosidl_runtime_py.convert import message_to_ordereddict as convert
rclpy.init();n=Node('failure_classification_component',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer(node=n);listener=TransformListener(tf,n);began=time.monotonic();deadline=began+155
stream=(OUT/'events.jsonl').open('w');events=[];pub=n.create_publisher(String,'/verification/classification',durable_qos(200))
maps=[];scans=[];checks=[];authority=[];nav_status=[];follow_status=[];commands=[];faults=[];runner=None;bridge=None;gate=True;relayed=withheld=0;core_offset=0;last_slot=object();launch=bag=None
def now():return n.get_clock().now().nanoseconds/1e9
def record(kind,details):
 row={'ros_s':now(),'wall_s':time.monotonic()-began,'event':kind,'details':details};events.append(row);stream.write(json.dumps(row)+'\n');stream.flush();pub.publish(String(data=json.dumps(row)));print(json.dumps(row),flush=True)
relay=n.create_publisher(Odometry,'/verification/authority_odom',qos_profile_sensor_data)
def odom(m):
 global relayed,withheld
 if gate:relay.publish(m);relayed+=1
 else:withheld+=1
def validation(m):
 d=json.loads(m.data);checks.append(d)
 if runner is not None:runner.admission_rejected(d)
 if d.get('accepted') is False:record('path_rejection',d)
def auth(m):
 d=json.loads(m.data);authority.append(d)
 if not d['valid']:record('native_unavailable',d)
n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
n.create_subscription(OccupancyGrid,'/map',maps.append,durable_qos())
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
n.create_subscription(String,'/mission/path_validation',validation,durable_qos(100))
n.create_subscription(String,'/mission/transition_state',auth,durable_qos(100))
n.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',nav_status.append,durable_qos(100))
n.create_subscription(GoalStatusArray,'/follow_path/_action/status',follow_status.append,durable_qos(100))
n.create_subscription(Twist,'/cmd_vel',lambda m:commands.append((now(),m.linear.x,m.angular.z)),10)
nav=ActionClient(n,NavigateToPose,'/navigate_to_pose');planner=ActionClient(n,ComputePathToPose,'/compute_path_to_pose');native=n.create_client(CheckExplorationPath,'/mission/check_exploration_path');cost=n.create_client(GetCostmap,'/global_costmap/get_costmap')
def bookkeeping():
 global core_offset,last_slot
 if runner is None:return
 bridge.check_timeouts();runner.tick(None,len(maps))
 active=runner.manager.active
 slot=active.attempt_id if active else None
 if slot!=last_slot:
  record('navigation_slot',{'attempt':slot,'quiescent':runner.quiescent,'attempts_total':runner.policy.total_attempts});last_slot=slot
 for e in runner.manager.events[core_offset:]:
  if e['event_type'] in ('navigation_result','state_changed','ownership_changed','cancellation_requested','cancellation_response','cancellation_confirmed'):record('core_'+e['event_type'],e)
 core_offset=len(runner.manager.events)
def wait(predicate,bound=10,*,tick=True):
 end=min(time.monotonic()+bound,deadline)
 while time.monotonic()<end:
  if launch and launch.poll() is not None:raise RuntimeError('navigation launch exited')
  if bag and bag.poll() is not None:raise RuntimeError('recorder exited')
  rclpy.spin_once(n,timeout_sec=.005)
  if tick:bookkeeping()
  if faults:raise RuntimeError('bridge fault: '+faults[-1])
  if predicate():return
 raise TimeoutError('bounded component wait expired')
def request(path=None):
 r=CheckExplorationPath.Request();r.clearance=.22;r.tracking_allowance=.1;r.stop_tolerance=.2;r.transition_limit=.5
 if path is not None:r.path=path
 return r
def pose():
 t=tf.lookup_transform('map','base_footprint',Time()).transform;p=t.translation;q=t.rotation
 return (p.x,p.y,2*math.atan2(q.z,q.w))
tree=write_exploration_tree(OUT,.22,.2,.1,.5)
def goal_message(a):
 g=runner.destinations.poses[a.destination_id];m=NavigateToPose.Goal();m.behavior_tree=tree;m.pose.header.frame_id='map';m.pose.header.stamp=n.get_clock().now().to_msg();m.pose.pose.position.x=g.x;m.pose.pose.position.y=g.y;m.pose.pose.orientation.z=math.sin(g.yaw/2);m.pose.pose.orientation.w=math.cos(g.yaw/2);runner.goal_stamp=now();record('navigation_submission',{'attempt':a.attempt_id,'request':a.request_id,'goal_stamp':runner.goal_stamp,'pose':[g.x,g.y,g.yaw],'active_before_submit':runner.manager.active.attempt_id});return m
def plan_message(g):
 m=ComputePathToPose.Goal();m.goal.header.frame_id='map';m.goal.header.stamp=n.get_clock().now().to_msg();m.goal.pose.position.x=g.x;m.goal.pose.position.y=g.y;m.goal.pose.orientation.z=math.sin(g.yaw/2);m.goal.pose.orientation.w=math.cos(g.yaw/2);m.planner_id='GridBased';return m
def audit(kind,a,d):record(kind,{'attempt':a.attempt_id,'request':a.request_id,**d})
preflight=None
def current():
 f=cost.call_async(GetCostmap.Request());wait(f.done);cm=f.result().map;g=grid_from_message(maps[-1]);master=master_grid(cm);state=None
 end=time.monotonic()+5
 while state is None and time.monotonic()<end:
  state=preflight.state(now(),time.monotonic());wait(lambda:True,.1)
 if state is None:raise RuntimeError('no fresh native state')
 return g,master,state,cm
def certify(g,m,state,goal):
 view=Survey(1,(goal,),True,True);context=(hash(g),hash(m),g.cell(*pose()[:2]),state.epoch,state.episode)
 end=time.monotonic()+8
 while time.monotonic()<end:
  selected=preflight.filter(view,context,runner.policy,now(),time.monotonic(),policy_now=now())
  if selected is not None:return selected,view,context
  wait(lambda:True,.1)
 raise RuntimeError('bounded full preflight expired')
base=ROOT/'ros2_ws/src/carehome_navigation/launch/navigation.launch.py';text=base.read_text();needle="authority=Node(package='carehome_navigation', executable='exploration_path_check', output='screen',"
assert text.count(needle)==1
derived=text.replace(needle,needle+"\n                   remappings=[('/odom','/verification/authority_odom')],")
launchfile=OUT/'component.launch.py';launchfile.write_text(derived)
(OUT/'launch-difference.json').write_text(json.dumps({'original':str(base),'original_sha256':hashlib.sha256(base.read_bytes()).hexdigest(),'only_change':"authority-only /odom remap to unchanged-message test relay; production files and all other inputs unchanged"},indent=2))
command=['ros2','launch',str(launchfile),'world:=care_home','gui:=false','rviz:=false','allow_unknown:=false','allow_topic_goals:=false','robot:=turtlebot3_burger']
topics=['/clock','/map','/pose','/scan','/odom','/verification/authority_odom','/tf','/tf_static','/cmd_vel_nav','/cmd_vel_smoothed','/cmd_vel','/collision_monitor_state','/plan','/received_global_plan','/mission/path_validation','/mission/transition_state','/mission/preflight_map','/mission/preflight_costmap','/mission/preflight_path','/mission/validated_path','/mission/path_validation_costmap','/verification/classification','/navigate_to_pose/_action/status','/navigate_to_pose/_action/feedback','/follow_path/_action/status','/follow_path/_action/feedback']
(OUT/'invocation.json').write_text(json.dumps({'launch':command,'topics':topics,'domain':186,'mission_launched':False,'ground_truth_used':False,'injected_fault':'withhold real odometry ONLY from native authority test relay','robot_and_configuration_unchanged':True,'wall_bound_s':155},indent=2))
ll=(OUT/'launch.log').open('w');bl=(OUT/'bag.log').open('w');report={};code=1
try:
 # Domain must be empty before this sole launch; no other owner may submit.
 end=time.monotonic()+1
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 assert all(name=='failure_classification_component' for name,ns in n.get_node_names_and_namespaces()),'domain186 occupied'
 bag=subprocess.Popen(['ros2','bag','record','--use-sim-time','--include-hidden-topics','--storage','mcap','--storage-preset-profile','zstd_fast','-o',str(OUT/'bag'),*topics],stdout=bl,stderr=subprocess.STDOUT,start_new_session=True);(OUT/'recorder-pid').write_text(str(bag.pid))
 launch=subprocess.Popen(command,stdout=ll,stderr=subprocess.STDOUT,start_new_session=True)
 wait(lambda:maps and scans and nav.server_is_ready() and planner.server_is_ready() and native.service_is_ready() and cost.service_is_ready() and tf.can_transform('map','base_footprint',Time()),65)
 life=n.create_client(GetState,'/bt_navigator/get_state');wait(life.service_is_ready)
 end=time.monotonic()+8
 while time.monotonic()<end:
  f=life.call_async(GetState.Request());wait(f.done)
  if f.result().current_state.id==3:break
 assert f.result().current_state.id==3,'navigator inactive'
 bridge=Nav2Bridge(nav,goal_message,audit=audit,fault=faults.append)
 runner=ExplorationRunner(bridge,now,uuid.uuid4().hex,'live-classification-component');bridge.manager=runner.manager
 preflight=CandidatePreflight(native,request,planner,plan_message,lambda:None,lambda k,d:record(k,d))
 g,m,state,cm=current();xy=pose();assert g.clear(*xy[:2],.42) and m.clear(*xy[:2],.42),'current full sensing disk unsafe'
 x,y,yaw=xy[0],xy[1],xy[2]+1.2
 goal=FrontierGoal(x,y,yaw,0.,g.fingerprint(x,y,1.22)+m.fingerprint(x,y,1.22),(),g.fingerprint(*xy[:2],.82)+m.fingerprint(*xy[:2],.82));record('component_candidate',{'pose':[x,y,yaw],'evidence':goal.evidence,'native_epoch':state.epoch,'remaining':state.remaining,'pose_limit':runner.policy.max_attempts,'work_limit':runner.policy.work_limit,'cooldown_s':runner.policy.retry_s})
 selected,view,context=certify(g,m,state,goal);assert selected.goals,'initial candidate preflight rejected'
 runner.tick(selected,len(maps));first=runner.current[0];wait(lambda:any(e['event']=='nav2_goal_accepted' for e in events))
 wait(lambda:any(c.get('role')=='planning' and c['accepted'] and c.get('goal_stamp')==runner.goal_stamp for c in checks) and any(any(s.status==2 for s in a.status_list) for a in follow_status),8)
 assert not runner.quiescent
 gate=False;gate_start=now();record('fault_injection_start',{'type':'withhold_authority_odometry','native_only':True,'active_attempt':runner.manager.active.attempt_id})
 wait(lambda:any(c.get('reason','').startswith('EVIDENCE_UNAVAILABLE:') and c.get('goal_stamp')==runner.goal_stamp for c in checks),3)
 typed=next(c for c in checks if c.get('reason','').startswith('EVIDENCE_UNAVAILABLE:') and c.get('goal_stamp')==runner.goal_stamp);record('typed_failure_observed',{'diagnostic':typed,'slot_owned_until_matching_result':not runner.quiescent})
 assert typed.get('initial_admission') is False,'did not exercise an executing goal'
 wait(lambda:runner.quiescent,5);record('matching_terminal_released_slot',{'request':first,'state':runner.manager.state_of(first).value,'attempts':runner.policy.total_attempts})
 assert runner.manager.state_of(first).value=='FAILED';assert runner.policy.total_attempts==1;assert runner.policy.deferred.get(goal.pose_key)!=goal.evidence
 gate=True;record('fault_injection_end',{'withheld_messages':withheld,'duration_ros_s':now()-gate_start})
 eligibility=runner.policy.eligible[goal.pose_key];assert now()<eligibility
 assert not runner.policy.can_attempt(goal,now());record('cooldown_holds',{'eligible_at':eligibility,'attempts':runner.policy.total_attempts,'slot_quiescent':runner.quiescent})
 wait(lambda:now()>=eligibility,18);assert runner.policy.can_attempt(goal,now())
 g2,m2,state2,cm2=current();assert state2.epoch==state.epoch
 selected,_,_=certify(g2,m2,state2,goal);assert selected.goals,'retry fresh preflight rejected'
 record('fresh_retry_eligible',{'remaining':state2.remaining,'epoch':state2.epoch,'eligible_at':eligibility,'same_pose_key':goal.pose_key,'same_candidate_evidence':goal.evidence,'attempts_before_dispatch':runner.policy.total_attempts,'fresh_live_endpoint_fingerprint_equal':g2.fingerprint(x,y,1.22)+m2.fingerprint(x,y,1.22)==goal.evidence})
 runner.tick(selected,len(maps));second=runner.current[0];assert second!=first;assert runner.policy.total_attempts==2
 wait(lambda:runner.quiescent,35);record('retry_terminal',{'request':second,'state':runner.manager.state_of(second).value,'attempts_total':runner.policy.total_attempts,'pose_attempts':runner.policy.pose_attempts[goal.pose_key]})
 assert runner.manager.state_of(second).value=='DELIVERED','actual component retry did not reach native success'
 # A current, unsafe stopping endpoint is checked BEFORE any navigation slot.
 g3,m3,state3,cm3=current();position=pose();bad=[]
 for cy in range(g3.height):
  for cx in range(g3.width):
   bx,by=g3.world(cx,cy);d=math.dist(position[:2],(bx,by))
   if .2<d<2.:
    if g3.clear(bx,by,.27) and m3.clear(bx,by,.27) and not(g3.clear(bx,by,.42) and m3.clear(bx,by,.42)):bad.append((d,bx,by))
 assert bad,'no observed geometric negative endpoint'
 _,bx,by=min(bad);negative=FrontierGoal(bx,by,0.,math.dist(position[:2],(bx,by)),g3.fingerprint(bx,by,1.22)+m3.fingerprint(bx,by,1.22),(),g3.fingerprint(*position[:2],.82)+m3.fingerprint(*position[:2],.82))
 accepted_before=sum(e['event']=='nav2_goal_accepted' for e in events);before_events=len(events)
 filtered,negative_view,negative_context=certify(g3,m3,state3,negative);assert not filtered.goals,'geometric negative unexpectedly admitted'
 rejected=[e for e in events[before_events:] if e['event']=='candidate_preflight' and e['details'].get('accepted') is False];assert rejected
 reason=rejected[-1]['details']['reason'];assert reason in ('endpoint clearance','remaining path clearance','remaining planning clearance','start transition approaches obstacle or is obstructed'),reason
 work=preflight.work;attempts=runner.policy.total_attempts
 for _ in range(10):
  again=preflight.filter(negative_view,negative_context,runner.policy,now(),time.monotonic(),policy_now=now());assert again is not None and not again.goals;wait(lambda:True,.1)
 assert preflight.work==work and runner.policy.total_attempts==attempts==2 and runner.quiescent
 assert sum(e['event']=='nav2_goal_accepted' for e in events)==accepted_before==2
 record('geometry_exclusion_preserved',{'pose':[bx,by],'reason':reason,'preflight_work':work,'repeat_work':preflight.work,'navigation_attempts':attempts,'repeated_navigation_submissions':0})
 # The real NavigateToPose server must never show two active UUIDs.
 max_active=max(sum(s.status in (1,2,3) for s in a.status_list) for a in nav_status)
 assert max_active<=1
 accepted=[e for e in events if e['event']=='nav2_goal_accepted'];results=[e for e in events if e['event']=='nav2_result'];assert len(accepted)==len(results)==2
 for a,r in zip(accepted,results):
  assert a['details']['attempt']==r['details']['attempt']
  uid=a['details']['goal_uuid'];assert any(any(list(s.goal_info.goal_id.uuid)==uid and s.status==r['details']['status'] for s in arr.status_list) for arr in nav_status),'raw status missing matching terminal'
 report={'passed':True,'scope':__doc__,'goal_acceptances':2,'matching_results':[e['details'] for e in results],'max_simultaneous_active_navigation_goals':max_active,'attempts_total':runner.policy.total_attempts,'pose_attempts':runner.policy.pose_attempts[goal.pose_key],'work_limit':runner.policy.work_limit,'cooldown_s':runner.policy.retry_s,'native_epoch_unchanged':state.epoch==state2.epoch==state3.epoch,'remaining_transition_samples':[state.remaining,state2.remaining,state3.remaining],'geometric_rejection':reason,'fault_withheld_messages':withheld,'mission_launched':False,'full_exploration_or_delivery_handover_demonstrated':False};code=0;record('component_passed',report)
except Exception as exc:
 report={'passed':False,'error':repr(exc),'mission_launched':False};record('component_failed',report)
finally:
 gate=True
 if bridge is not None:bridge.cancel_for_shutdown()
 if runner is not None:
  end=time.monotonic()+5
  while not runner.quiescent and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
  report['quiescent_before_shutdown']=runner.quiescent
 if launch is not None:
  manager=n.create_client(ManageLifecycleNodes,'/lifecycle_manager_navigation/manage_nodes')
  if manager.service_is_ready():
   req=ManageLifecycleNodes.Request();req.command=ManageLifecycleNodes.Request.SHUTDOWN;f=manager.call_async(req);end=time.monotonic()+7
   while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
  slam=n.create_client(ChangeState,'/slam_toolbox/change_state')
  if slam.service_is_ready():
   for transition in (Transition.TRANSITION_DEACTIVATE,Transition.TRANSITION_CLEANUP):
    req=ChangeState.Request();req.transition.id=transition;f=slam.call_async(req);end=time.monotonic()+3
    while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
  if launch.poll() is None:
   launch.send_signal(signal.SIGINT)
   try:launch.wait(timeout=12)
   except subprocess.TimeoutExpired:
    os.killpg(launch.pid,signal.SIGTERM)
    try:launch.wait(timeout=6)
    except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGKILL);launch.wait()
 if bag is not None and bag.poll() is None:
  bag.send_signal(signal.SIGINT)
  try:bag.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(bag.pid,signal.SIGTERM);bag.wait(timeout=5)
 report.update(launch_exit=launch.returncode if launch else None,bag_exit=bag.returncode if bag else None,wall_s=time.monotonic()-began,relayed_odometry=relayed,withheld_odometry=withheld)
 (OUT/'result.json').write_text(json.dumps(report,indent=2)+'\n');stream.close();ll.close();bl.close();n.destroy_node();rclpy.try_shutdown()
raise SystemExit(code)

"""Short real NavFn/SLAM start-band diagnostic; never a full mission.

The arena is a physical test fixture; goals and clearance use live grids only.
Robot include and spawn are copied unchanged. No saved map or ground-truth input.
"""
import argparse,json,math,os,signal,subprocess,time,tarfile,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
from collections import Counter
from ament_index_python.packages import get_package_share_directory

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--case',choices=['exit','no-exit'],required=True)
p.add_argument('--name',required=True)
p.add_argument('--controlled-navfn-start',action='store_true',help='controlled half-cell ComputePath start perturbation; real FollowPath execution, not a NavigateToPose mission')
p.add_argument('--connector-reproduction',action='store_true',help='east-wall fixture and bounded native-planner probes for a rejected quantized connector')
p.add_argument('--require-connector-repair',action='store_true',help='positive must use a certified replacement of a rejected raw connector')
p.add_argument('--output-root',type=Path,default=root/'simulation/outputs/start-transition-2026-11-27')
a=p.parse_args();a.connector_reproduction=a.connector_reproduction or a.controlled_navfn_start;os.chdir(root);out=a.output_root.resolve()/a.name;out.mkdir(parents=True,exist_ok=False)
if a.controlled_navfn_start:
    build=out/'controller-probe';build.mkdir()
    (build/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(connector_probe)\n'+
        ''.join('find_package('+name+' REQUIRED)\n' for name in ('ament_cmake','rclcpp','behaviortree_cpp','tf2_ros','nav_msgs','nav2_msgs','rclcpp_action'))+
        'add_executable(connector_follow "'+str(root/'tests/connector_follow_probe.cpp')+'")\n'+
        'target_compile_features(connector_follow PRIVATE cxx_std_17)\n'+
        'ament_target_dependencies(connector_follow rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs rclcpp_action)\n')
    with (out/'probe-build.log').open('w') as log:
        subprocess.run(['cmake','-S',str(build),'-B',str(build/'build')],stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['cmake','--build',str(build/'build'),'-j2'],stdout=log,stderr=subprocess.STDOUT,check=True)
(out/'executed-harness.py').write_bytes(Path(__file__).read_bytes())
source_files=sorted(p for p in (root/'ros2_ws/src/carehome_navigation').rglob('*')
                    if p.is_file() and '__pycache__' not in p.parts)
with tarfile.open(out/'navigation-source.tar.gz','w:gz') as archive:
    for path in source_files:archive.add(path,arcname=str(path.relative_to(root)))
(out/'source-hashes.json').write_text(json.dumps({str(path.relative_to(root)):hashlib.sha256(path.read_bytes()).hexdigest()
                                               for path in source_files},indent=2))
fixture=out/'fixture';share=fixture/'share/carehome_simulation'
actual=Path(get_package_share_directory('carehome_simulation'))
(fixture/'share/ament_index/resource_index/packages').mkdir(parents=True)
(fixture/'share/ament_index/resource_index/packages/carehome_simulation').write_text('')
(share/'worlds').mkdir(parents=True)
for name in ('launch','config','models'):(share/name).symlink_to(actual/name,target_is_directory=True)
source=ET.parse(actual/'worlds/care_home.sdf');world=source.getroot().find('world')
robot=next(i for i in world.findall('include') if i.findtext('name')=='carehome_robot')
before=ET.tostring(robot)
for inc in list(world.findall('include')):
    if inc is not robot:world.remove(inc)
ground=ET.SubElement(world,'model',name='diagnostic_ground');ET.SubElement(ground,'static').text='true'
link=ET.SubElement(ground,'link',name='ground')
for kind in ('collision','visual'):
    e=ET.SubElement(link,kind,name=kind);plane=ET.SubElement(ET.SubElement(e,'geometry'),'plane')
    ET.SubElement(plane,'normal').text='0 0 1';ET.SubElement(plane,'size').text='20 20'
def box(name,x,y,sx,sy):
    m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true'
    ET.SubElement(m,'pose').text=f'{x-3.1} {y-4.0} .4 0 0 0'
    l=ET.SubElement(m,'link',name='body')
    for kind in ('collision','visual'):
        b=ET.SubElement(ET.SubElement(ET.SubElement(l,kind,name=kind),'geometry'),'box')
        ET.SubElement(b,'size').text=f'{sx} {sy} .8'
# Observe an open arena first. Close walls added after a guarded sensing turn
# reproduce the master-only reserve deficit without editing either map.
box('west',-1.55,0,.1,4.2);box('east',3.,0,.1,4.2)
box('north',.75,2.05,4.6,.1);box('south',.75,-2.05,4.6,.1)
assert ET.tostring(robot)==before
source.write(share/'worlds/care_home.sdf',encoding='utf-8',xml_declaration=True)
(out/'world.sdf').write_bytes((share/'worlds/care_home.sdf').read_bytes())
(out/'slam.yaml').write_bytes((share/'config/slam.yaml').read_bytes())
params=root/'ros2_ws/src/carehome_navigation/config/nav2_params.yaml'
(out/'nav2_params.yaml').write_bytes(params.read_bytes())
os.environ.update(ROS_DOMAIN_ID='97',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='start-transition-'+a.name)
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import NavigateToPose,ComputePathToPose,FollowPath
from nav2_msgs.srv import GetCostmap
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer,TransformListener
from carehome_task_manager.node import durable_qos
from carehome_navigation.mission_node import grid_from_message,write_exploration_tree
from carehome_navigation.selection import master_grid
rclpy.init();n=Node('start_transition_diagnostic',parameter_overrides=[Parameter('use_sim_time',value=True)])
end=time.monotonic()+1.
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
if any(name!='start_transition_diagnostic' for name,ns in n.get_node_names_and_namespaces()):
    n.destroy_node();rclpy.try_shutdown();raise RuntimeError('occupied diagnostic domain97')
tf=Buffer(node=n);listener=TransformListener(tf,n)
maps=[];scans=[];checks=[];commands=[];states=[];odom=[]
n.create_subscription(OccupancyGrid,'/map',maps.append,durable_qos())
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
n.create_subscription(Odometry,'/odom',odom.append,qos_profile_sensor_data)
n.create_subscription(String,'/mission/path_validation',lambda m:checks.append(json.loads(m.data)),durable_qos(100))
n.create_subscription(Twist,'/cmd_vel',lambda m:commands.append((n.get_clock().now().nanoseconds/1e9,m.linear.x,m.angular.z)),10)
n.create_subscription(GoalStatusArray,'/follow_path/_action/status',states.append,durable_qos(10))
nav=ActionClient(n,NavigateToPose,'navigate_to_pose');planner=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
cost=n.create_client(GetCostmap,'/global_costmap/get_costmap')
pub=n.create_publisher(String,'start_transition/events',durable_qos(100))
stream=(out/'observer.jsonl').open('w');began=time.monotonic()
def record(event,data):
    entry={'ros_s':n.get_clock().now().nanoseconds/1e9,'wall_elapsed':time.monotonic()-began,'event':event,'details':data}
    stream.write(json.dumps(entry)+'\n');stream.flush();pub.publish(String(data=json.dumps(entry)))
launch_env=dict(os.environ,AMENT_PREFIX_PATH=str(fixture)+os.pathsep+os.environ['AMENT_PREFIX_PATH'])
command=['ros2','launch','carehome_navigation','navigation.launch.py','world:=care_home','robot:=turtlebot3_burger','rviz:=false','gui:=false',
         'allow_unknown:=false','allow_topic_goals:=false','params_file:='+str(out/'nav2_params.yaml')]
topics=['/clock','/scan','/map','/odom','/tf','/tf_static','/plan','/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed',
 '/mission/path_validation','/mission/validated_path','/received_global_plan','/mission/path_validation_costmap','/global_costmap/costmap_raw','/global_costmap/costmap_raw_updates',
 '/local_costmap/costmap_raw','/local_costmap/costmap','/local_costmap/published_footprint','/global_costmap/published_footprint',
 '/navigate_to_pose/_action/status','/navigate_to_pose/_action/feedback','/follow_path/_action/status','/follow_path/_action/feedback',
 '/simulation/ground_truth','/pose','/slam_toolbox/graph_visualization','/start_transition/events']
(out/'invocation.json').write_text(json.dumps({'case':a.case,'argv':command,'topics':topics,'ROS_DOMAIN_ID':97,
 'robot_include_unchanged':True,'ground_truth_offline_only':True,'saved_map':False,'mission_launched':False,'controlled_navfn_start':a.controlled_navfn_start,'connector_reproduction':a.connector_reproduction,'require_connector_repair':a.require_connector_repair,'physical_obstacles_after_guarded_sensing':True},indent=2))
launchlog=(out/'launch.log').open('w');baglog=(out/'bag.log').open('w');launch=bag=handle=result=probe=probe_log=None
report={};code=1
def wait(pred,budget=20):
    end=time.monotonic()+budget
    while time.monotonic()<end:
        if bag and bag.poll() is not None:raise RuntimeError('recorder exited')
        if launch and launch.poll() is not None:raise RuntimeError('launch exited')
        rclpy.spin_once(n,timeout_sec=.02)
        if pred():return
    raise TimeoutError('bounded short diagnostic')
def get_grids():
    f=cost.call_async(GetCostmap.Request());wait(f.done)
    return grid_from_message(maps[-1]),master_grid(f.result().map)
def position():
    t=tf.lookup_transform('map','base_footprint',Time()).transform.translation;return (t.x,t.y)
try:
    bag=subprocess.Popen(['ros2','bag','record','--use-sim-time','--include-hidden-topics','--storage','sqlite3','-o',str(out/'bag'),*topics],
                         stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True)
    (out/'recorder-pid').write_text(str(bag.pid))
    launch=subprocess.Popen(command,env=launch_env,stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True)
    wait(lambda:maps and scans and odom and nav.server_is_ready() and planner.server_is_ready() and cost.service_is_ready()
         and tf.can_transform('map','base_footprint',Time()),65)
    life=n.create_client(GetState,'/bt_navigator/get_state');wait(life.service_is_ready)
    for _ in range(20):
        f=life.call_async(GetState.Request());wait(f.done)
        if f.result().current_state.id==3:break
        until=time.monotonic()+.5;wait(lambda:time.monotonic()>until,2)
    assert f.result().current_state.id==3,'Nav2 not active'
    g,m=get_grids();xy=position()
    assert g.clear(*xy,.42) and m.clear(*xy,.42),'initial sensing disk not observed safe'
    sensing=NavigateToPose.Goal();sensing.pose.header.frame_id='map';sensing.pose.header.stamp=n.get_clock().now().to_msg()
    sensing.pose.pose.position.x,sensing.pose.pose.position.y=xy
    sensing.pose.pose.orientation.z=math.sin(.6);sensing.pose.pose.orientation.w=math.cos(.6)
    sensing.behavior_tree=write_exploration_tree(out,.22,.2,.1,.5)
    record('guarded_sensing_requested',convert(sensing))
    f=nav.send_goal_async(sensing);wait(f.done);handle=f.result();assert handle.accepted
    result=handle.get_result_async();wait(result.done,25);response=result.result()
    record('guarded_sensing_terminal',{'status':response.status,'result':convert(response.result)})
    assert response.status==4 and response.result.error_code==0,'guarded sensing failed'
    previous=maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9
    wait(lambda:maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9>previous,4)
    # Create physical collision/visual geometry; never write occupancy values or
    # supply its coordinates as a localisation/planning observation.
    obstacle=ET.Element('sdf',version='1.9');model=ET.SubElement(obstacle,'model',name='band_fixture')
    ET.SubElement(model,'static').text='true'
    def obstacle_box(name,x,y,sx,sy):
        link=ET.SubElement(model,'link',name=name);ET.SubElement(link,'pose').text=f'{x-3.1} {y-4.0} .4 0 0 0'
        for kind in ('collision','visual'):
            e=ET.SubElement(link,kind,name=kind);b=ET.SubElement(ET.SubElement(e,'geometry'),'box')
            ET.SubElement(b,'size').text=f'{sx} {sy} .8'
    if a.case=='exit':obstacle_box('east' if a.connector_reproduction else 'west',.35 if a.connector_reproduction else -.35,0,.1,3.)
    else:
        obstacle_box('north',-.6,.35,3.,.1);obstacle_box('south',-.6,-.35,3.,.1)
    obstacle_file=out/'physical-obstacle.sdf';ET.ElementTree(obstacle).write(obstacle_file,encoding='utf-8',xml_declaration=True)
    create=['gz','service','-s','/world/carehome/create','--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean',
            '--timeout','3000','--req','sdf_filename: '+json.dumps(str(obstacle_file))+' allow_renaming: false']
    record('physical_obstacle_creation_requested',{'argv':create})
    created=subprocess.run(create,capture_output=True,text=True,timeout=5)
    record('physical_obstacle_creation_result',{'returncode':created.returncode,'stdout':created.stdout,'stderr':created.stderr})
    assert created.returncode==0 and 'data: true' in created.stdout,'physical fixture creation failed'
    until=time.monotonic()+1.5;wait(lambda:time.monotonic()>until,3)
    g,m=get_grids();xy=position();commands.clear();checks.clear()
    initial={'pose':xy,'slam_022':g.clear(*xy,.22),'master_022':m.clear(*xy,.22),
             'slam_032':g.clear(*xy,.32),'master_032':m.clear(*xy,.32)}
    record('initial',initial);report['initial']=initial
    assert initial['slam_022'] and initial['master_022'],'no nominally safe start'
    assert not (initial['slam_032'] and initial['master_032']),'start not in reserve band: invalid reproduction'
    # Manual test regions only; every actual endpoint is live observed .42-clear.
    from carehome_navigation.start_transition import transition_segment
    targets=([(-.8,-.6),(-.8,.6),(-.7,-.9),(-.7,.9),(-.6,-1.2),(-.6,1.2)]
             if a.connector_reproduction else [(.8,0.) if a.case=='exit' else (1.8,0.)])
    safe=[g.world(*c) for c in g.eroded_cells(.42) if m.clear(*g.world(*c),.42)]
    selected=False
    offsets=[(0.,0.)] if not a.controlled_navfn_start else [(dx,dy) for dx,dy in ((0.,0.),(.025,0),(-.025,0),(0,.025),(0,-.025),(.025,.025),(.025,-.025),(-.025,.025),(-.025,-.025))]
    for target,offset in [(target,offset) for target in targets for offset in offsets]: # bounded non-motion probes
        candidates=[q for q in safe if math.dist(q,target)<.65 and (a.case!='exit' or math.dist(q,xy)>.4)]
        if not candidates:continue
        xy_goal=min(candidates,key=lambda q:math.dist(q,target))
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg()
        goal.pose.pose.position.x,goal.pose.pose.position.y=xy_goal;goal.pose.pose.orientation.w=1.
        goal.behavior_tree=write_exploration_tree(out,.22,.2,.1,.5)
        req=ComputePathToPose.Goal();req.goal=goal.pose;req.planner_id='GridBased'
        if a.controlled_navfn_start:
            req.use_start=True;req.start.header=goal.pose.header;req.start.pose.position.x=xy[0]+offset[0];req.start.pose.position.y=xy[1]+offset[1];req.start.pose.orientation.w=1.
            record('controlled_planner_start',{'actual_robot_map':xy,'synthetic_planner_start_offset_m':offset,'start':convert(req.start),'purpose':'half-cell start alignment perturbation only; no sensor/TF/odometry injection'})
        f=planner.send_goal_async(req);wait(f.done);ph=f.result();assert ph.accepted
        pr=ph.get_result_async();wait(pr.done);plan=pr.result()
        record('native_plan',{'status':plan.status,'result':convert(plan.result)})
        if plan.status!=4 or not plan.result.path.poses:continue
        if a.connector_reproduction:
            g,m=get_grids();xy=position();points=[(q.pose.position.x,q.pose.position.y) for q in plan.result.path.poses]
            best=math.dist(xy,points[0])**2;closest=points[0];nxt=0
            for i,(u,v) in enumerate(zip(points,points[1:]),1):
                dx,dy=v[0]-u[0],v[1]-u[1];length=dx*dx+dy*dy
                f=max(0.,min(1.,((xy[0]-u[0])*dx+(xy[1]-u[1])*dy)/length)) if length else 0.
                q=(u[0]+f*dx,u[1]+f*dy);d=math.dist(xy,q)**2
                if d<best:best=d;closest=q;nxt=i
            old_ok=all(transition_segment(grid,xy,closest,.22,.32) for grid in (g,m));join=None
            for i in range(nxt,len(points)):
                q=points[i]
                if math.dist(xy,q)>.5 or not all(grid.clear(*q,.32) and transition_segment(grid,xy,q,.22,.32) for grid in (g,m)):continue
                if all(transition_segment(grid,u,v,.32,.32) for u,v in zip(points[i:],points[i+1:]) for grid in (g,m)) and all(grid.clear(*points[-1],.42) for grid in (g,m)):
                    join=i;break
            record('live_connector_probe',{'controlled_start_offset':offset,'robot':xy,'closest':closest,'old_connection_certified':old_ok,'safe_forward_join':join,'goal':xy_goal,'no_motion_probe':True})
            if old_ok or join is None:continue
        selected=True;break
    assert selected,'no live native path reproduces the rejected connection with a certified alternative'
    old_controller_ids={bytes(s.goal_info.goal_id.uuid) for msg in states for s in msg.status_list}
    controlled_execution=a.controlled_navfn_start and offset!=(0.,0.)
    if controlled_execution:
        record('navigation_requested',{'action':'FollowPath via production guards','source':'real ComputePathToPose with controlled start perturbation','goal':convert(goal)})
        sent=n.get_clock().now().nanoseconds/1e9
        raw=plan.result.path;file=out/'real-navfn-path.txt'
        file.write_text(f'{raw.header.stamp.sec} {raw.header.stamp.nanosec}\n'+''.join(f'{p.pose.position.x:.17g} {p.pose.position.y:.17g}\n' for p in raw.poses))
        from ament_index_python.packages import get_package_prefix
        lib=Path(get_package_prefix('carehome_navigation'))/'lib'
        probe_log=(out/'controlled-follow.log').open('w')
        probe=subprocess.Popen([str(out/'controller-probe/build/connector_follow'),str(lib/'libcarehome_exploration_plan_bt_node.so'),str(lib/'libcarehome_exploration_path_guard_bt_node.so'),'/opt/ros/jazzy/lib/libnav2_follow_path_action_bt_node.so',str(file),'--ros-args','-p','use_sim_time:=true'],stdout=probe_log,stderr=subprocess.STDOUT,start_new_session=True)
        wait(lambda:probe.poll() is not None,65)
        fresh=lambda:[v for msg in states for v in msg.status_list if bytes(v.goal_info.goal_id.uuid) not in old_controller_ids]
        wait(lambda:any(v.status in (4,5,6) for v in fresh()),4)
        terminal=next(v for v in reversed(fresh()) if v.status in (4,5,6))
        client=n.create_client(FollowPath.Impl.GetResultService,'/follow_path/_action/get_result');wait(client.service_is_ready)
        req=FollowPath.Impl.GetResultService.Request();req.goal_id=terminal.goal_info.goal_id
        f=client.call_async(req);wait(f.done);r=f.result()
        record('navigation_terminal',{'action':'FollowPath controlled NavFn start','status':r.status,'result':convert(r.result),'probe_exit':probe.returncode})
        assert probe.returncode==0 and r.status==4 and r.result.error_code==0,'controlled connector did not finish'
    else:
        record('navigation_requested',convert(goal));sent=n.get_clock().now().nanoseconds/1e9
        f=nav.send_goal_async(goal,feedback_callback=lambda msg:record('navigation_feedback',convert(msg.feedback)))
        wait(f.done);handle=f.result();assert handle.accepted
        result=handle.get_result_async();wait(result.done,35);r=result.result()
        record('navigation_terminal',{'status':r.status,'result':convert(r.result)})
    until=time.monotonic()+1.;wait(lambda:time.monotonic()>until,3)
    g,m=get_grids();final=position()
    planning=[c for c in checks if c.get('role')=='planning' and c['stamp']>=sent]
    moves=[c for c in commands if c[0]>=sent and (abs(c[1])>1e-5 or abs(c[2])>1e-5)]
    controller_states=[s.status for msg in states for s in msg.status_list if bytes(s.goal_info.goal_id.uuid) not in old_controller_ids]
    (out/'final-map.json').write_text(json.dumps(convert(maps[-1])))
    report.update(controlled_navfn_start=controlled_execution,selected_planner_start_offset_m=offset,scenario_ran=True,status=r.status,error_code=r.result.error_code,goal=xy_goal,final=final,
      final_slam_022=g.clear(*final,.22),final_master_022=m.clear(*final,.22),
      final_slam_032=g.clear(*final,.32),final_master_032=m.clear(*final,.32),
      tracking_connection_checks=sum(c.get('tracking_connection',False) and c['accepted'] for c in planning),
      maximum_tracking_deviation_m=max([c.get('tracking_deviation',0.) for c in planning]+[0.]),
      connector_repaired_checks=sum(c.get('connector_repaired',False) and c['accepted'] for c in planning),
      connector_new_count=sum(c.get('connector_new',False) and c['accepted'] for c in planning),
      connector_original_reasons=dict(Counter(c.get('connector_original_reason','') for c in planning if c.get('connector_repaired') and c['accepted'])),
      planning_checks=len(planning),rejections=dict(Counter(c['reason'] for c in planning if not c['accepted'])),
      transition_accepted=sum(c['accepted'] and c['transition'] for c in planning),
      normal_accepted=sum(c['accepted'] and not c['transition'] for c in planning),
      max_transition_travel=max([c['transition_travel'] for c in planning]+[0]),nonzero_commands=len(moves),
      controller_states=controller_states,estimated_displacement=math.dist(initial['pose'],final))
    if a.case=='exit':
        passed=(r.status==4 and r.result.error_code==0 and report['transition_accepted']>0
                and report['normal_accepted']>0 and report['final_slam_032'] and report['final_master_032']
                and report['estimated_displacement']>.02 and report['max_transition_travel']<=.5
                and (not a.require_connector_repair or report['connector_repaired_checks']>0))
    else:
        passed=(r.status==6 and planning and any(not c['accepted'] for c in planning) and not moves
                and not controller_states and report['estimated_displacement']<.01)
    report['expected_outcome_observed']=bool(passed);code=0 if passed else 1
except Exception as exc:
    record('failure',{'error':repr(exc)});report.update(scenario_ran=False,error=repr(exc))
finally:
    if handle and result and not result.done():
        handle.cancel_goal_async()
        try:wait(result.done,8);report['cleanup_terminal_confirmed']=True
        except Exception:report['cleanup_terminal_confirmed']=False
    def stop(proc,first):
        if proc is None:return
        for sig,budget in ((signal.SIGINT,first),(signal.SIGTERM,5),(signal.SIGKILL,3)):
            try:
                if sig==signal.SIGINT and proc.poll() is None:proc.send_signal(sig)
                else:os.killpg(proc.pid,sig)
            except ProcessLookupError:break
            end=time.monotonic()+budget
            while time.monotonic()<end:
                proc.poll()
                try:os.killpg(proc.pid,0)
                except ProcessLookupError:return
                time.sleep(.05)
    try:
        stop(probe,5)
        if probe_log:probe_log.close()
        stop(launch,15)
    finally:stop(bag,20)
    report.update(launch_exit=launch.returncode if launch else None,bag_exit=bag.returncode if bag else None)
    (out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
    stream.close();launchlog.close();baglog.close();n.destroy_node();rclpy.try_shutdown()
raise SystemExit(code)

"""Short real Gazebo control diagnostic, not an exploration/delivery mission.

Same TurtleBot3 and start pose, in an isolated physical corner arena.
Navigation uses fresh scans/SLAM and a safe goal in the live map; no truth input.
"""
import argparse,json,math,os,signal,subprocess,time
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from corner_evidence import controller_states, terminal_controller_state

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--name',required=True)
p.add_argument('--controlled',action='store_true',help='sensor-derived tight controller-input path, NOT NavFn output')
p.add_argument('--unsafe-path',action='store_true',help='negative controlled input: require guard rejection before motion')
p.add_argument('--planning-margin',type=float,default=.1,help='0 is a diagnostic legacy-admission control; execution guard always .22 m')
p.add_argument('--output-root',type=Path,default=root/'simulation/outputs/corner-tracking')
args=p.parse_args()
if args.unsafe_path and not args.controlled:p.error('--unsafe-path requires --controlled')
if not math.isfinite(args.planning_margin) or args.planning_margin<0:p.error('invalid planning margin')
os.chdir(root);base=args.output_root.resolve();base.mkdir(parents=True,exist_ok=True)
out=base/args.name;out.mkdir(exist_ok=False)
if args.controlled:
    build=base/'native-probe';build.mkdir(exist_ok=True)
    (build/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(corner_probe)\n'+
        ''.join('find_package('+name+' REQUIRED)\n' for name in ('ament_cmake','rclcpp','behaviortree_cpp','tf2_ros','nav_msgs','nav2_msgs','rclcpp_action'))+
        'add_executable(corner_follow "'+str(root/'tests/corner_follow_probe.cpp')+'")\n'+
        'target_compile_features(corner_follow PRIVATE cxx_std_17)\n'+
        'ament_target_dependencies(corner_follow rclcpp behaviortree_cpp tf2_ros nav_msgs nav2_msgs rclcpp_action)\n')
    with (out/'build-probe.log').open('w') as log:
        subprocess.run(['cmake','-S',str(build),'-B',str(build/'build')],stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['cmake','--build',str(build/'build'),'-j2'],stdout=log,stderr=subprocess.STDOUT,check=True)

(out/'executed-harness.py').write_bytes(Path(__file__).read_bytes())
fixture=base/'corner-wide-prefix';share=fixture/'share/carehome_simulation'
if not share.exists():
    actual=Path(get_package_share_directory('carehome_simulation'))
    (fixture/'share/ament_index/resource_index/packages').mkdir(parents=True)
    (fixture/'share/ament_index/resource_index/packages/carehome_simulation').write_text('')
    (share/'worlds').mkdir(parents=True)
    for name in ('launch','config','models'):(share/name).symlink_to(actual/name,target_is_directory=True)
    source=ET.parse(actual/'worlds/care_home.sdf');world=source.getroot().find('world')
    robot=next(i for i in world.findall('include') if i.findtext('name')=='carehome_robot')
    robot_before=ET.tostring(robot)
    for include in list(world.findall('include')):
        if include is not robot:world.remove(include)
    ground=ET.SubElement(world,'model',name='diagnostic_ground');ET.SubElement(ground,'static').text='true'
    link=ET.SubElement(ground,'link',name='ground')
    for kind in ('collision','visual'):
        e=ET.SubElement(link,kind,name=kind);g=ET.SubElement(e,'geometry');plane=ET.SubElement(g,'plane')
        ET.SubElement(plane,'normal').text='0 0 1';ET.SubElement(plane,'size').text='20 20'
    def box(name,x,y,sx,sy):
        m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true'
        ET.SubElement(m,'pose').text=f'{x-3.1} {y-4.0} .4 0 0 0'
        l=ET.SubElement(m,'link',name='body')
        for kind in ('collision','visual'):
            e=ET.SubElement(l,kind,name=kind);b=ET.SubElement(ET.SubElement(e,'geometry'),'box')
            ET.SubElement(b,'size').text=f'{sx} {sy} .8'
    box('corner',.9,.6,.6,1.2)
    box('south',.7,-1.4,4.4,.1)
    box('north',.7,2.05,4.4,.1)
    box('west',-1.55,.3,.1,3.6)
    box('east',2.95,.3,.1,3.6)
    assert ET.tostring(robot)==robot_before
    source.write(share/'worlds/care_home.sdf',encoding='utf-8',xml_declaration=True)
    (fixture/'manifest.json').write_text(json.dumps({'isolated_physical_corner_arena':True,'robot_include_unchanged':True,
        'coordinates_used_only_for_world_fixture':True,'navigation_uses_live_scan_slam_only':True},indent=2))
params=yaml.safe_load((root/'ros2_ws/src/carehome_navigation/config/nav2_params.yaml').read_text())
controller_angle=params['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_min_angle']
config=out/'nav2_params.yaml';config.write_text(yaml.safe_dump(params,sort_keys=False))
os.environ.update(ROS_DOMAIN_ID='97',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='footprint-'+args.name)
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from action_msgs.msg import GoalStatusArray
from nav2_msgs.srv import GetCostmap
from rcl_interfaces.srv import GetParameters
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer,TransformListener
from carehome_task_manager.node import durable_qos
from carehome_navigation.mission_node import grid_from_message,write_exploration_tree
from carehome_navigation.selection import master_grid
rclpy.init();n=Node('short_tracking_diagnostic',parameter_overrides=[Parameter('use_sim_time',value=True)])
preflight=time.monotonic()+1.5
while time.monotonic()<preflight:rclpy.spin_once(n,timeout_sec=.05)
if any(name!='short_tracking_diagnostic' for name,namespace in n.get_node_names_and_namespaces()):
    n.destroy_node();rclpy.try_shutdown();raise RuntimeError('refusing occupied diagnostic ROS domain97')
tf=Buffer(node=n);listener=TransformListener(tf,n);maps=[];scans=[];checks=[];commands=[];processed=[];follow_status=[]
n.create_subscription(OccupancyGrid,'/map',maps.append,durable_qos())
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
n.create_subscription(String,'/mission/path_validation',lambda m:checks.append(json.loads(m.data)),durable_qos(100))
n.create_subscription(PoseWithCovarianceStamped,'/pose',processed.append,10)
n.create_subscription(Twist,'/cmd_vel',lambda m:commands.append((n.get_clock().now().nanoseconds/1e9,m.linear.x,m.angular.z)),10)
n.create_subscription(GoalStatusArray,'/follow_path/_action/status',follow_status.append,durable_qos(10))
nav=ActionClient(n,NavigateToPose,'navigate_to_pose');planner=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
cost=n.create_client(GetCostmap,'/global_costmap/get_costmap')
publisher=n.create_publisher(String,'tracking_diagnostic/events',durable_qos(100))
stream=(out/'observer.jsonl').open('w');started=time.monotonic()
def record(event,data):
    r={'ros_s':n.get_clock().now().nanoseconds/1e9,'wall_elapsed':time.monotonic()-started,'event':event,'details':data}
    stream.write(json.dumps(r)+'\n');stream.flush();publisher.publish(String(data=json.dumps(r)));return r
launch_env=dict(os.environ)
launch_env['AMENT_PREFIX_PATH']=str(fixture)+os.pathsep+os.environ['AMENT_PREFIX_PATH']
command=['ros2','launch','carehome_navigation','navigation.launch.py','world:=care_home','robot:=turtlebot3_burger','rviz:=false','gui:=false',
         'allow_unknown:=false','allow_topic_goals:=false','params_file:='+str(config)]
launchlog=(out/'launch.log').open('w');launch=None
topics=['/clock','/map','/scan','/odom','/tf','/tf_static','/plan','/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed',
 '/mission/path_validation','/mission/path_validation_costmap','/global_costmap/costmap_raw','/global_costmap/costmap_raw_updates',
 '/local_costmap/costmap_raw','/local_costmap/costmap','/simulation/ground_truth','/lookahead_point','/curvature_lookahead_point',
 '/local_costmap/published_footprint','/global_costmap/published_footprint',
 '/received_global_plan','/is_rotating_to_heading','/slam_toolbox/pose','/pose','/slam_toolbox/graph_visualization',
 '/tracking_diagnostic/events','/navigate_to_pose/_action/status','/navigate_to_pose/_action/feedback',
 '/follow_path/_action/status','/follow_path/_action/feedback']
baglog=(out/'bag.log').open('w');bag=None
bag_command=['ros2','bag','record','--use-sim-time','--include-hidden-topics',
 '--storage','sqlite3','-o',str(out/'bag'),*topics]
(out/'invocation.json').write_text(json.dumps({'argv':command,'environment':{k:os.environ[k] for k in ('ROS_DOMAIN_ID','GZ_PARTITION')},
 'fixture_prefix':str(fixture),'planning_allowance_m':args.planning_margin,'controlled_polyline':args.controlled,
 'physical_obstacle_after_safe_sensing':False,'controller_angle':controller_angle,'topics':topics,'fresh_sensor_slam':True,
 'no_ground_truth_navigation_input':True,'no_robot_change':True},indent=2)+'\n')
(out/'world.sdf').write_bytes((share/'worlds/care_home.sdf').read_bytes())
(out/'slam.yaml').write_bytes((share/'config/slam.yaml').read_bytes())
tree=write_exploration_tree(out,.22,.2,args.planning_margin)
handle=future=probe=probe_log=None;report={};code=1
def wait(predicate,budget=20):
    end=time.monotonic()+budget
    while time.monotonic()<end:
        if bag is not None and bag.poll() is not None:raise RuntimeError('recorder exited')
        if launch is not None and launch.poll() is not None:raise RuntimeError('launch exited')
        rclpy.spin_once(n,timeout_sec=.03)
        if predicate():return
    raise TimeoutError('bounded targeted check')
try:
    launch=subprocess.Popen(command,env=launch_env,stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True)
    bag=subprocess.Popen(bag_command,stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True)
    (out/'recorder-pid').write_text(str(bag.pid))
    wait(lambda:maps and scans and nav.server_is_ready() and planner.server_is_ready() and cost.service_is_ready()
         and tf.can_transform('map','base_footprint',Time()),60)
    lifecycle=n.create_client(GetState,'/bt_navigator/get_state');wait(lifecycle.service_is_ready)
    for _ in range(20):
        f=lifecycle.call_async(GetState.Request());wait(f.done)
        if f.result().current_state.id==3:break
        end=time.monotonic()+.5;wait(lambda:time.monotonic()>end,2)
    assert f.result().current_state.id==3
    client=n.create_client(GetParameters,'/controller_server/get_parameters');wait(client.service_is_ready)
    req=GetParameters.Request();req.names=['FollowPath.rotate_to_heading_min_angle']
    f=client.call_async(req);wait(f.done);record('actual_controller_parameter',message_to_ordereddict(f.result()))
    sc=n.create_client(GetParameters,'/slam_toolbox/get_parameters');wait(sc.service_is_ready)
    request=GetParameters.Request();request.names=['check_min_dist_and_heading_precisely','minimum_travel_distance',
        'minimum_travel_heading','loop_search_space_dimension','distance_variance_penalty']
    f=sc.call_async(request);wait(f.done)
    record('actual_slam_parameters',{'names':request.names,'response':message_to_ordereddict(f.result())})
    f=cost.call_async(GetCostmap.Request());wait(f.done);master=master_grid(f.result().map)
    g=grid_from_message(maps[-1]);pose=tf.lookup_transform('map','base_footprint',Time()).transform.translation
    record('initial',{'pose':[pose.x,pose.y],'map':message_to_ordereddict(maps[-1].header),'clear_022':g.clear(pose.x,pose.y,.22)})
    assert g.clear(pose.x,pose.y,.22) and master.clear(pose.x,pose.y,.22),'initial sensor footprint not safe'
    def target_cells():
        return [g.world(*c) for c in g.eroded_cells(.42)
                if 1.8<g.world(*c)[0]<2.5 and -.95<g.world(*c)[1]<-.5
                and master.clear(*g.world(*c),.42)]
    targets=target_cells()
    if args.controlled:
        prefix=Path(get_package_share_directory('carehome_navigation')).parents[1]
        probe_args=[str(base/'native-probe/build/corner_follow'),str(prefix/'lib/libcarehome_exploration_path_guard_bt_node.so'),
                    '/opt/ros/jazzy/lib/libnav2_follow_path_action_bt_node.so',str(out/'controlled-path.txt'),str(args.planning_margin),
                    '--ros-args','-p','use_sim_time:=true']
        probe_log=(out/'controlled-follow.log').open('w')
        probe=subprocess.Popen(probe_args,stdout=probe_log,stderr=subprocess.STDOUT,start_new_session=True)
    # Bounded autonomous sensing rotation through the SAME guard. Its
    # .42m stopping disk is observed in both grids; a circular .22m safety
    # disk is yaw-invariant. Never rotate if the disk is not certified.
    assert g.clear(pose.x,pose.y,.42) and master.clear(pose.x,pose.y,.42)
    sense=NavigateToPose.Goal();sense.pose.header.frame_id='map';sense.pose.header.stamp=n.get_clock().now().to_msg()
    sense.pose.pose.position.x=pose.x;sense.pose.pose.position.y=pose.y
    sense.pose.pose.orientation.z=math.sin(.6);sense.pose.pose.orientation.w=math.cos(.6);sense.behavior_tree=tree
    record('bounded_sensing_rotation_requested',message_to_ordereddict(sense))
    f=nav.send_goal_async(sense);wait(f.done);handle=f.result();assert handle.accepted
    future=handle.get_result_async();wait(future.done,25);r=future.result()
    record('bounded_sensing_rotation_terminal',{'status':r.status,'result':message_to_ordereddict(r.result)})
    assert r.status==4 and r.result.error_code==0,'sensing action failed; do not proceed'
    # Require a subsequent observed map/current master snapshot; no map
    # edits or unknown-as-free substitution is permitted.
    last_stamp=maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9
    wait(lambda:maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9>last_stamp,3)
    f=cost.call_async(GetCostmap.Request());wait(f.done);master=master_grid(f.result().map)
    g=grid_from_message(maps[-1]);targets=target_cells()
    if not targets:
        safe=[g.world(*c) for c in g.eroded_cells(.42) if master.clear(*g.world(*c),.42)]
        sx,sy=min(safe,key=lambda xy:math.dist(xy,(.2,-.35)))
        stage=NavigateToPose.Goal();stage.pose.header.frame_id='map';stage.pose.header.stamp=n.get_clock().now().to_msg()
        stage.pose.pose.position.x=sx;stage.pose.pose.position.y=sy;stage.pose.pose.orientation.w=1.;stage.behavior_tree=tree
        record('observed_staging_goal_requested',message_to_ordereddict(stage))
        f=nav.send_goal_async(stage);wait(f.done);handle=f.result();assert handle.accepted
        future=handle.get_result_async();wait(future.done,25);r=future.result()
        record('observed_staging_goal_terminal',{'status':r.status,'result':message_to_ordereddict(r.result)})
        assert r.status==4,'short sensing/staging move failed'
        previous=maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9
        wait(lambda:maps[-1].header.stamp.sec+maps[-1].header.stamp.nanosec/1e9>previous,3)
        f=cost.call_async(GetCostmap.Request());wait(f.done);master=master_grid(f.result().map)
        g=grid_from_message(maps[-1]);targets=target_cells()
    assert targets,'no safe observed goal in manually specified local-map target region'
    x,y=min(targets,key=lambda p:math.dist(p,(2.1,-.7)))
    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg()
    goal.pose.pose.position.x=x;goal.pose.pose.position.y=y;goal.pose.pose.orientation.w=1.;goal.behavior_tree=tree
    if args.controlled:
        # Diagnostic controller input only, NOT a native NavFn returned path.
        # Derive the envelope from SLAM and master lethal rectangles, never SDF.
        rectangles=[(grid.world(cx,cy)[0]-grid.resolution/2,grid.world(cx,cy)[1]-grid.resolution/2,
                     grid.world(cx,cy)[0]+grid.resolution/2)
                    for grid in (g,master) for cy in range(grid.height) for cx in range(grid.width)
                    if grid.data[cy*grid.width+cx]>20 and .45<grid.world(cx,cy)[0]<1.4
                    and -.15<grid.world(cx,cy)[1]<1.4]
        assert rectangles,'sensor obstacle envelope missing'
        xmin=min(c[0] for c in rectangles);ymin=min(c[1] for c in rectangles);xmax=max(c[2] for c in rectangles)
        robot=tf.lookup_transform('map','base_footprint',Time()).transform.translation
        def controlled(radius):
            points=[(robot.x,robot.y),(xmin-radius,ymin)]
            points += [(xmin+radius*math.cos(t),ymin+radius*math.sin(t)) for t in [math.pi+j*math.pi/72 for j in range(1,37)]]
            points += [(xmax+.45,ymin-radius),(x,y)]
            return points
        def nominal_clear(points):
            if not g.clear(*points[-1],.42) or not master.clear(*points[-1],.42):return False
            for a,b in zip(points,points[1:]):
                count=max(1,math.ceil(math.dist(a,b)/.001))
                for i in range(count+1):
                    q=(a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count)
                    if not g.clear(*q,.22) or not master.clear(*q,.22):return False
            return True
        selected=(.18,controlled(.18)) if args.unsafe_path else next(((r,controlled(r)) for r in (.224,.226,.23,.235,.24,.25,.27,.29,.31,.33,.35) if nominal_clear(controlled(r))),None)
        assert selected,'no nominally valid controlled tight path; no motion requested'
        radius,points=selected
        pre_ids={bytes(v.goal_info.goal_id.uuid).hex() for m in follow_status for v in m.status_list}
        control_start=n.get_clock().now().nanoseconds/1e9
        record('controlled_polyline_requested',{'path':points,'envelope_from_slam_and_master_lethal_cells':[xmin,ymin,xmax],
               'radius':radius,'planning_allowance':args.planning_margin,'not_native_planner_output':True,'deliberately_unsafe_negative_input':args.unsafe_path})
        pending_path=out/'controlled-path.pending'
        pending_path.write_text(''.join(f'{px:.17g} {py:.17g}\n' for px,py in points))
        pending_path.replace(out/'controlled-path.txt')
        try:wait(lambda:probe.poll() is not None,65)
        finally:
            if probe.poll() is None:
                os.killpg(probe.pid,signal.SIGINT)
                try:probe.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(probe.pid,signal.SIGKILL);probe.wait(timeout=3)
            probe_log.close()
        def new_states():
            return controller_states([message_to_ordereddict(m) for m in follow_status],pre_ids,control_start)
        if args.planning_margin==0 and not args.unsafe_path:
            wait(lambda:terminal_controller_state(new_states()),5)
        else:
            drained=time.monotonic()+.3
            wait(lambda:time.monotonic()>=drained,2)
            if new_states():wait(lambda:terminal_controller_state(new_states()),5)
        observed_states=new_states()
        controller_confirmed=terminal_controller_state(observed_states)
        record('controlled_polyline_terminal',{'exit':probe.returncode,'new_controller_states':observed_states,
               'controller_status_confirmed':controller_confirmed,'no_controller_goal_observed':not observed_states})
        response=None  # controlled BT outcome is not a NavigateToPose result
    else:
        record('navigation_requested',message_to_ordereddict(goal))
        f=nav.send_goal_async(goal);wait(f.done);handle=f.result();assert handle.accepted
        future=handle.get_result_async();wait(future.done,60)
        response=future.result();record('navigation_terminal',{'status':response.status,'result':message_to_ordereddict(response.result)})
    end=time.monotonic()+2;wait(lambda:time.monotonic()>end,4)
    (out/'final-map.json').write_text(json.dumps(message_to_ordereddict(maps[-1])))
    p=tf.lookup_transform('map','base_footprint',Time()).transform.translation
    (out/'final-pose.json').write_text(json.dumps({'x':p.x,'y':p.y}))
    report={'scenario_ran':True,'actual_status':response.status if not args.controlled else None, 'controlled_bt_exit':probe.returncode if args.controlled else None,'error_code':response.result.error_code if not args.controlled else None,
        'guard_reasons':dict(__import__('collections').Counter(c['reason'] for c in checks if not c['accepted'])),
        'guard_checks':len(checks),'final_slam_clear_022':grid_from_message(maps[-1]).clear(p.x,p.y,.22),
        'last_scan_stamp':message_to_ordereddict(scans[-1].header),'terminal_confirmed':(controller_confirmed if args.controlled and observed_states else None) if args.controlled else response.status in (4,5,6),
        'controller_angle':controller_angle,'navigation_goal_map':[x,y], 'controlled_bt_probe':args.controlled, 'planning_allowance':args.planning_margin}
    if args.controlled:
        relevant=[c for c in checks if c['stamp']>=control_start and not c['accepted']]
        expected=('current footprint clearance',) if args.planning_margin==0 and not args.unsafe_path else ('remaining path clearance','endpoint clearance','path connection clearance')
        report['new_controller_states']=observed_states
        report['controller_status_confirmed']=controller_confirmed
        report['no_controller_goal_observed']=not observed_states
        moving=sum(abs(v)>1e-5 or abs(w)>1e-5 for t,v,w in commands if t>=control_start)
        report['nonzero_commands_after_controlled_request']=moving
        passed=probe.returncode==1 and any(c['reason'] in expected for c in relevant)
        if args.planning_margin>0 or args.unsafe_path:passed=passed and not observed_states and moving==0
        else:passed=passed and controller_confirmed
    else:passed=response.status==4 and response.result.error_code==0
    report['expected_scenario_outcome_observed']=passed
    code=0 if passed else 1
except Exception as exc:
    record('failure',{'error':repr(exc)});report={'scenario_ran':False,'error':repr(exc)}
finally:
    if handle is not None and future is not None and not future.done():
        handle.cancel_goal_async()
        try:wait(future.done,10);report['terminal_confirmed']=True
        except Exception:report['terminal_confirmed']=False;code=1
    def stop_group(proc,initial_budget):
        if proc is None:return
        for sig,budget in ((signal.SIGINT,initial_budget),(signal.SIGTERM,5),(signal.SIGKILL,3)):
            try:
                # ros2 launch forwards its first interrupt to its children.
                # Signal its leader once; group escalation still catches orphans.
                if sig==signal.SIGINT and proc.poll() is None:proc.send_signal(sig)
                else:os.killpg(proc.pid,sig)
            except ProcessLookupError:break
            until=time.monotonic()+budget
            while time.monotonic()<until:
                proc.poll()
                try:os.killpg(proc.pid,0)
                except ProcessLookupError:return
                time.sleep(.05)
        if proc.poll() is None:proc.wait(timeout=1)
    try:
        stop_group(probe,5)
        if probe_log is not None:probe_log.close()
    finally:
        try:stop_group(launch,15)
        finally:stop_group(bag,20)
    report.update(launch_exit=launch.returncode if launch else None,bag_exit=bag.returncode if bag else None)
    (out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
    stream.close();launchlog.close();baglog.close();n.destroy_node();rclpy.try_shutdown()
raise SystemExit(code)

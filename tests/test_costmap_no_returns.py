"""Real Nav2 layer, synthetic laser/TF: configuration regression, not Gazebo evidence."""
import importlib.util, math, os, signal, subprocess, sys, tempfile, time, unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
ENABLED=(sys.platform=='linux' and os.environ.get('RUN_COSTMAP_INTEGRATION')=='1'
         and importlib.util.find_spec('rclpy') is not None)

@unittest.skipUnless(ENABLED,'opt-in Jazzy costmap integration uses synthetic scans')
class CostmapNoReturnTests(unittest.TestCase):
    def test_local_scan_configuration_clears_removed_hit_but_not_invalid_ranges(self):
        self.check_layer('local_costmap')

    def test_global_scan_configuration_clears_removed_hit_but_not_invalid_ranges(self):
        self.check_layer('global_costmap')

    def test_global_live_ray_clears_historical_hit_preserving_walls_and_unknown(self):
        self.check_layer('global_costmap', historical_map=True)

    def check_layer(self, section, historical_map=False):
        import yaml,rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import OccupancyGrid
        from geometry_msgs.msg import TransformStamped
        from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
        from lifecycle_msgs.srv import ChangeState
        from lifecycle_msgs.msg import Transition
        from nav2_msgs.srv import GetCostmap
        from rclpy.qos import QoSProfile,DurabilityPolicy
        from ament_index_python.packages import get_package_prefix
        source=yaml.safe_load((ROOT/'ros2_ws/src/carehome_navigation/config/nav2_params.yaml').read_text())
        scan_config=dict(source[section][section]['ros__parameters']['obstacle_layer']['scan'])
        scan_config['topic']='/clearing_scan'
        params={'use_sim_time':False,'global_frame':'clearing_odom','robot_base_frame':'clearing_base',
                'rolling_window':True,'track_unknown_space':section=='global_costmap','width':4,'height':4,'resolution':.05,
                'update_frequency':10.,'publish_frequency':10.,'robot_radius':.11,
                'plugins':['obstacle_layer'],'always_send_full_costmap':True,
                'obstacle_layer':{'plugin':source[section][section]['ros__parameters']['obstacle_layer']['plugin'],'enabled':True,
                                  'footprint_clearing_enabled':source[section][section]['ros__parameters']['obstacle_layer'].get('footprint_clearing_enabled',True),
                                  'observation_sources':'scan','scan':scan_config,
                                  'combination_method':source[section][section]['ros__parameters']['obstacle_layer'].get('combination_method',1)}}
        if historical_map:
            params['track_unknown_space']=True
            params['width']=8;params['height']=8
            params['plugins']=['static_layer','obstacle_layer']
            params['static_layer']={'plugin':'nav2_costmap_2d::StaticLayer','map_topic':'/clearing_map',
                                    'map_subscribe_transient_local':True}
        domain=96;context=Context();rclpy.init(context=context,domain_id=domain)
        node=Node('synthetic_costmap_probe',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        publisher=node.create_publisher(LaserScan,'/clearing_scan',qos_profile_sensor_data)
        broadcaster=StaticTransformBroadcaster(node)
        transforms=[]
        for parent,child,z in [('clearing_odom','clearing_base',0.),('clearing_base','clearing_laser',.2)]:
            transform=TransformStamped();transform.header.stamp=node.get_clock().now().to_msg()
            transform.header.frame_id=parent;transform.child_frame_id=child
            transform.transform.translation.z=z;transform.transform.rotation.w=1.;transforms.append(transform)
        broadcaster.sendTransform(transforms)
        map_publisher=None
        if historical_map:
            map_publisher=node.create_publisher(OccupancyGrid,'/clearing_map',
                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            static=OccupancyGrid();static.header.frame_id='clearing_odom'
            static.header.stamp=node.get_clock().now().to_msg()
            static.info.resolution=.05;static.info.width=160;static.info.height=160
            static.info.origin.position.x=-4.;static.info.origin.position.y=-4.
            static.info.origin.orientation.w=1.;static.data=[0]*25600
            # Historical trolley, a wall with a current finite echo, an unseen
            # wall and an unobserved unknown cell. Only an observed free ray may
            # clear the old hit; a finite wall beyond marking range stays occupied.
            for x,y in ((100,80),(80,100),(60,100),(120,120)):static.data[y*160+x]=100
            static.data[60*160+60]=-1
            map_publisher.publish(static)
        scan=LaserScan();scan.header.frame_id='clearing_laser';scan.angle_min=0.;scan.angle_max=2*math.pi
        scan.angle_increment=2*math.pi/360;scan.range_min=.12;scan.range_max=3.5
        def spin_until(predicate,seconds,label):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                executor.spin_once(timeout_sec=.02)
                if predicate():return
            self.fail('timeout: '+label)
        with tempfile.TemporaryDirectory() as directory:
            config=Path(directory)/'params.yaml';config.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
            log=Path(directory)/'costmap.log';output=log.open('w')
            env=dict(os.environ,ROS_DOMAIN_ID=str(domain))
            # Standalone Nav2 unloads layer DSOs before NodeBase releases their
            # callback groups on this Jazzy build. Retain the same libraries
            # for the test process lifetime; do not change mission settings.
            env['LD_PRELOAD']=':'.join([
                str(Path(get_package_prefix('nav2_costmap_2d'))/'lib/liblayers.so'),
                str(Path(get_package_prefix('carehome_navigation'))/'lib/liblive_obstacle_layer.so')])
            binary=Path(get_package_prefix('nav2_costmap_2d'))/'lib/nav2_costmap_2d/nav2_costmap_2d'
            process=subprocess.Popen([str(binary),
                '--ros-args','--params-file',str(config),'-r','__ns:=/clearing_test','-r','__node:=clearing_costmap'],
                env=env,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                def service(suffix):
                    return next((name for name,types in node.get_service_names_and_types() if name.endswith(suffix) and name.startswith('/clearing_test/')),None)
                spin_until(lambda:service('/change_state'),15,'costmap lifecycle discovery')
                lifecycle=node.create_client(ChangeState,service('/change_state'))
                spin_until(lifecycle.service_is_ready,5,'lifecycle connection')
                for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
                    request=ChangeState.Request();request.transition.id=transition
                    future=lifecycle.call_async(request);spin_until(future.done,10,'lifecycle transition')
                    self.assertTrue(future.result().success,log.read_text())
                spin_until(lambda:service('/get_costmap'),5,'costmap service discovery')
                client=node.create_client(GetCostmap,service('/get_costmap'))
                spin_until(lambda:client.service_is_ready() and publisher.get_subscription_count()>0,5,'scan connection')
                def feed(value,seconds=1.0,stamp_offset=0.):
                    end=time.monotonic()+seconds
                    while time.monotonic()<end:
                        scan.header.stamp=rclpy.time.Time(nanoseconds=
                            node.get_clock().now().nanoseconds+int(stamp_offset*1e9)).to_msg()
                        scan.ranges=[float('nan')]*361;scan.ranges[0]=value
                        if historical_map:
                            scan.ranges[90]=1.0
                            scan.ranges[45]=math.sqrt(8.)
                        publisher.publish(scan);executor.spin_once(timeout_sec=.02);time.sleep(.02)
                def hit_cost(x=1.,y=0.,exact=False):
                    future=client.call_async(GetCostmap.Request());spin_until(future.done,5,'costmap response')
                    grid=future.result().map;info=grid.metadata;r=info.resolution
                    cx=math.floor((x-info.origin.position.x)/r);cy=math.floor((y-info.origin.position.y)/r)
                    if exact:return grid.data[cy*info.size_x+cx]
                    # Endpoint rounding may choose a neighbour. Unknown (255)
                    # is a sentinel, not a cost larger than a lethal hit (254).
                    values=[grid.data[y*info.size_x+x] for y in range(cy-1,cy+2) for x in range(cx-1,cx+2)]
                    known=[v for v in values if v!=255]
                    return max(known) if known else 255
                feed(1.0);self.assertEqual(hit_cost(),254,'finite hit did not mark lethal cost: '+log.read_text())
                feed(float('nan'));self.assertEqual(hit_cost(),254,'NaN incorrectly cleared an obstacle')
                feed(-float('inf'));self.assertEqual(hit_cost(),254,'too-close -Inf incorrectly cleared an obstacle')
                feed(float('inf'),1.5)
                self.assertEqual(hit_cost(),0,
                    'live free ray did not clear historical occupied cell' if historical_map else
                    section+' retained a removed hit after valid +Inf observations')
                if historical_map:
                    self.assertEqual(hit_cost(0.,1.),254,'current finite wall was cleared')
                    self.assertEqual(hit_cost(2.,2.),254,'finite wall beyond marking range was cleared')
                    self.assertEqual(hit_cost(-1.,1.),254,'unobserved historical wall was cleared')
                    self.assertEqual(hit_cost(-.975,-.975,exact=True),255,'unobserved unknown space became free')
                    # A formerly cleared cell is not evidence for clearing a
                    # newer map when no current valid ray observes that cell.
                    feed(float('nan'))
                    static.header.stamp=node.get_clock().now().to_msg()
                    static.data[80*160+116]=100  # new wall at a formerly cleared 1.8 m cell
                    map_publisher.publish(static)
                    feed(float('nan'),1.5)
                    self.assertEqual(hit_cost(),254,'historical free cell hid newer map occupancy')
                    self.assertEqual(hit_cost(1.8,0.),254,'past ray hid a newly mapped wall')
                    feed(float('inf'),1.,stamp_offset=-2.)
                    self.assertEqual(hit_cost(),254,'old-stamped scans cleared an obstacle')
                    feed(float('inf'),1.,stamp_offset=2.)
                    self.assertEqual(hit_cost(),254,'future-stamped scans cleared an obstacle')
                    # A rejected future sample must not resurrect when its stamp
                    # catches up with the clock and no replacement scan arrived.
                    until=time.monotonic()+2.8
                    while time.monotonic()<until:
                        executor.spin_once(timeout_sec=.05)
                        self.assertEqual(hit_cost(),254,'buffered future scan became valid later')
                    feed(float('inf'),1.5)
                    self.assertEqual(hit_cost(),0,'fresh clearing ray failed to resume')
                    until=time.monotonic()+1.5
                    while time.monotonic()<until:executor.spin_once(timeout_sec=.02)
                    self.assertEqual(hit_cost(),254,'stale last scan kept clearing map occupancy')
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:process.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
                output.close();executor.remove_node(node);node.destroy_node();executor.shutdown();context.try_shutdown()
            self.assertEqual(process.returncode,0,'standalone costmap crashed during teardown: '+log.read_text())

"""Actual Jazzy BT navigator topic endpoints, no Gazebo or mock navigation results."""
import importlib.util,os,signal,subprocess,sys,tempfile,time,unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
PACKAGE=ROOT/'ros2_ws/src/carehome_navigation'
ENABLED=(sys.platform=='linux' and os.environ.get('RUN_NAV2_OWNERSHIP_INTEGRATION')=='1'
         and importlib.util.find_spec('launch_ros') is not None)

def launch_module(filename):
    spec=importlib.util.spec_from_file_location('routing_'+filename.replace('.','_'),PACKAGE/'launch'/filename)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

@unittest.skipUnless(ENABLED,'opt-in Jazzy BT navigator endpoint checks')
class ManagedGoalRoutingTests(unittest.TestCase):
    def test_managed_launches_disable_direct_topic_goals(self):
        from launch.actions import IncludeLaunchDescription
        from launch import LaunchDescription
        def includes(entity):
            if isinstance(entity,IncludeLaunchDescription):
                yield dict(entity.launch_arguments)
                return
            children=(entity.entities if isinstance(entity,LaunchDescription)
                      else entity.get_sub_entities() or [])
            for child in children:yield from includes(child)
        for filename in ('mission.launch.py','delivery_navigation.launch.py'):
            arguments=list(includes(launch_module(filename).generate_launch_description()))
            self.assertTrue(any(a.get('allow_topic_goals')=='false' for a in arguments),filename)

    def test_managed_navigator_cannot_subscribe_to_room_label_topic(self):
        self.check_navigator(False)

    def test_standalone_navigator_preserves_its_topic_goal_endpoint(self):
        self.check_navigator(True)

    def check_navigator(self,allowed):
        import yaml,rclpy
        from launch import LaunchContext
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from lifecycle_msgs.srv import ChangeState
        from lifecycle_msgs.msg import Transition
        launch_context=LaunchContext()
        launch_context.launch_configurations.update(params_file=str(PACKAGE/'config/nav2_params.yaml'),
            nav2_delay_s='0',lifecycle_delay_s='0',allow_unknown='false',allow_topic_goals=str(allowed).lower())
        servers=launch_module('navigation.launch.py').delayed_nav2(launch_context)[0].actions
        remappings=None
        for server in servers:
            server._perform_substitutions(launch_context)
            if server.node_name.endswith('/bt_navigator'):
                remappings=server.expanded_remapping_rules or []
        self.assertIsNotNone(remappings)
        context=Context();rclpy.init(context=context,domain_id=97)
        probe=Node('managed_routing_probe',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(probe)
        def wait(predicate,seconds,label):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                executor.spin_once(timeout_sec=.05)
                if predicate():return
            self.fail('timeout: '+label)
        with tempfile.TemporaryDirectory() as temporary:
            params=yaml.safe_load((PACKAGE/'config/nav2_params.yaml').read_text())['bt_navigator']['ros__parameters']
            params['use_sim_time']=False
            config=Path(temporary)/'params.yaml';config.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
            log=Path(temporary)/'navigator.log';output=log.open('w')
            command=['ros2','run','nav2_bt_navigator','bt_navigator','--ros-args',
                     '--params-file',str(config),'-r','__ns:=/routing_test']
            for source,target in remappings:command+=['-r',source+':='+target]
            process=subprocess.Popen(command,env=dict(os.environ,ROS_DOMAIN_ID='97'),stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                client=probe.create_client(ChangeState,'/routing_test/bt_navigator/change_state')
                wait(client.service_is_ready,15,'navigator lifecycle discovery')
                request=ChangeState.Request();request.transition.id=Transition.TRANSITION_CONFIGURE
                future=client.call_async(request);wait(future.done,20,'configure navigator')
                self.assertTrue(future.result().success,log.read_text())
                topic='/routing_test/goal_pose'
                def endpoints():return [e.node_name for e in probe.get_subscriptions_info_by_topic(topic)]
                if allowed:wait(lambda:'bt_navigator' in endpoints(),5,'standalone goal subscriber')
                else:
                    wait(lambda:bool(probe.get_subscriptions_info_by_topic('/routing_test/navigation/unmanaged_goal_pose')),5,'isolated unmanaged topic subscriber')
                    self.assertNotIn('bt_navigator',endpoints(),log.read_text())
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:process.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
                output.close();executor.remove_node(probe);probe.destroy_node();executor.shutdown();context.try_shutdown()

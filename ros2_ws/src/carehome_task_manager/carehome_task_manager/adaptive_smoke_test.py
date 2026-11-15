"""ROS-only adaptive fixture: real action cancellation/status, no physical robot."""
import json
import time
import uuid
import rclpy
from rclpy.node import Node
from carehome_interfaces.msg import (BlockageObservation, DecisionEvent, DeliveryRequest,
                                     DeliveryStatus, NavigationOwnership)
from carehome_interfaces.srv import SetDeliveryReadiness
from .node import durable_qos


class AdaptiveClient(Node):
    def __init__(self):
        super().__init__('adaptive_delivery_mock_test')
        self.ownership=None
        self.events=[]
        self.statuses=[]
        self.prefix='adaptive-'+uuid.uuid4().hex+'-'
        self.create_subscription(NavigationOwnership,'delivery/ownership',self._ownership,durable_qos())
        self.create_subscription(DecisionEvent,'delivery/events',self.events.append,durable_qos(100))
        self.create_subscription(DeliveryStatus,'delivery/status',self.statuses.append,durable_qos(100))
        self.publisher=self.create_publisher(DeliveryRequest,'delivery/requests',100)
        self.blockage=self.create_publisher(BlockageObservation,'delivery/blockage',100)
        self.service=self.create_client(SetDeliveryReadiness,'delivery/set_readiness')

    def _ownership(self,message):
        self.ownership=message

    def core_events(self,name,room=None):
        return [e for e in self.events if e.source=='task_manager' and e.event_type==name
                and (room is None or e.request_id==self.prefix+room)]

    def delivered(self,room):
        return any(m.request_id==self.prefix+room and m.state=='DELIVERED' for m in self.statuses)

    def raw_result(self,attempt,status):
        return any(e.event_type=='nav2_result' and e.attempt_id==attempt
                   and json.loads(e.details_json)['status']==status
                   and json.loads(e.details_json)['error_code']==0 for e in self.events)


def main(args=None):
    rclpy.init(args=args)
    node=AdaptiveClient()
    deadline=time.monotonic()+20
    stage='initial discovery'

    def until(condition):
        while rclpy.ok() and not condition():
            if time.monotonic()>deadline:
                raise RuntimeError('adaptive mock timed out: '+stage)
            rclpy.spin_once(node,timeout_sec=.05)
        if not rclpy.ok():
            raise RuntimeError('ROS shut down during adaptive smoke')

    try:
        until(lambda: node.ownership is not None and node.service.service_is_ready()
              and node.publisher.get_subscription_count()>0 and node.blockage.get_subscription_count()>0)
        owner=node.ownership
        if not owner.quiescent or owner.ready:
            raise RuntimeError('use a fresh isolated adaptive mock launch')
        for room,priority in (('room_2',3),('room_1',2),('room_3',1)):
            message=DeliveryRequest()
            message.run_id=owner.run_id; message.request_id=node.prefix+room
            message.destination_id=room; message.priority=priority; message.created_at=owner.timestamp
            node.publisher.publish(message)
        stage='admission of all three requests'
        until(lambda: all(node.core_events('request_accepted',room) for room in ('room_1','room_2','room_3')))
        grant=SetDeliveryReadiness.Request()
        g=grant.readiness
        g.run_id=owner.run_id; g.timestamp=owner.timestamp
        g.ready=True; g.phase='DELIVERING'; g.owner='DELIVERY'
        g.ownership_id='adaptive-grant-'+uuid.uuid4().hex; g.map_session_id='mock-map'
        g.reason='adaptive mock fixture; no exploration or physical navigation'
        future=node.service.call_async(grant); until(future.done)
        if not future.result().accepted:
            raise RuntimeError(future.result().reason)
        stage='blocked first-goal feedback'
        until(lambda: any(m.request_id==node.prefix+'room_2' and m.state=='ACTIVE' for m in node.statuses)
              and len([e for e in node.core_events('navigation_feedback','room_2')
                       if json.loads(e.details_json).get('distance_remaining')==1.0])>=2)
        submitted=node.core_events('goal_submitted','room_2')[0]
        observation=BlockageObservation()
        observation.run_id=owner.run_id
        observation.attempt_id=submitted.attempt_id; observation.ownership_id=g.ownership_id
        observation.destination_id='room_2'; observation.observation_id=uuid.uuid4().hex
        observation.source='adaptive-smoke-detector-fixture'
        origin=owner.clock_origin.sec+owner.clock_origin.nanosec/1e9
        observation.timestamp=node.get_clock().now().nanoseconds/1e9-origin
        observation.valid_until=observation.timestamp+5
        observation.status='BLOCKED'
        node.blockage.publish(observation)
        stage='terminal cancellation, postponement and replacement delivery'
        until(lambda: node.core_events('cancellation_confirmed','room_2')
              and node.raw_result(submitted.attempt_id,5)
              and any(m.request_id==node.prefix+'room_2' and m.attempt_id==submitted.attempt_id
                      and m.state=='POSTPONED' for m in node.statuses)
              and node.delivered('room_1'))
        cancelled=node.core_events('cancellation_confirmed','room_2')[0]
        postponed=node.core_events('request_postponed','room_2')[0]
        replacement=node.core_events('goal_submitted','room_1')[0]
        if not submitted.sequence<cancelled.sequence<postponed.sequence<replacement.sequence:
            raise RuntimeError('replacement was submitted before terminal cancellation and postponement')
        stage='all matching successful deliveries and restored urgent priority'
        until(lambda: all(node.delivered(room) for room in ('room_1','room_2','room_3'))
              and len(node.core_events('completion'))==3
              and all(node.raw_result(e.attempt_id,4) for e in node.core_events('completion')
                      if e.request_id.startswith(node.prefix)))
        completions=[e.request_id[len(node.prefix):] for e in node.core_events('completion')
                     if e.request_id.startswith(node.prefix)]
        if completions!=['room_1','room_2','room_3']:
            raise RuntimeError('unexpected completion order: '+repr(completions))
        g.ready=False; g.owner='NONE'; g.phase='STOPPED'
        g.timestamp=node.get_clock().now().nanoseconds/1e9-origin
        future=node.service.call_async(grant); until(future.done)
        if not future.result().accepted or not future.result().quiescent:
            raise RuntimeError('mock ownership did not revoke quiescently')
        print(json.dumps({'mode':'adaptive ROS mock; no Gazebo/Nav2 navigation',
                          'persistent_blockage_verified':True,'terminal_cancellation_verified':True,
                          'postponed_status_verified':True,'matching_nav_results_verified':True,
                          'delivery_order':completions,'passed':True},sort_keys=True))
    finally:
        node.destroy_node(); rclpy.try_shutdown()

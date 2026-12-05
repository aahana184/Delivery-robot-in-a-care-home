"""Fresh-map exploration and leased delivery handover, serialized by one executor."""
import hashlib
import json
import math
from dataclasses import replace
from pathlib import Path
import signal
import sys
import tempfile
import time
import uuid

import rclpy
from carehome_interfaces.msg import DecisionEvent, NavigationOwnership
from carehome_interfaces.srv import SetDeliveryReadiness, CheckExplorationPath
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException

from carehome_task_manager.integration import DestinationRegistry
from carehome_task_manager.nav2_bridge import Nav2Bridge
from carehome_task_manager.node import durable_qos
from .exploration import Grid, ExplorationRunner, survey
from .health import NavigationHealth
from .mission import MissionController
from .selection import SelectionCostmap
from .preflight import CandidatePreflight
from .readiness import ResidualReadiness
from .localisation import ScanPoseBuffer


def write_exploration_tree(directory, clearance, stop_tolerance, tracking_allowance=0.1,
                           start_transition_m=0.5):
    from ament_index_python.packages import get_package_share_directory
    if (not math.isfinite(clearance) or clearance <= 0
            or not math.isfinite(stop_tolerance) or stop_tolerance < 0
            or not math.isfinite(tracking_allowance) or tracking_allowance < 0
            or not math.isfinite(start_transition_m) or start_transition_m <= 0):
        raise ValueError('invalid exploration path-clearance parameters')
    template = Path(get_package_share_directory('carehome_navigation'))/'config/exploration.xml.in'
    output = Path(directory)/'exploration.xml'
    output.write_text(template.read_text().replace('@CLEARANCE@', repr(clearance))
                      .replace('@STOP_TOLERANCE@', repr(stop_tolerance))
                      .replace('@TRACKING_ALLOWANCE@', repr(tracking_allowance))
                      .replace('@TRANSITION_MAX@', repr(start_transition_m)))
    return str(output)


def seconds(stamp):
    return stamp.sec+stamp.nanosec/1e9


def grid_from_message(message):
    origin = message.info.origin
    q = origin.orientation
    if (message.header.frame_id != 'map' or abs(q.x) > 1e-5 or abs(q.y) > 1e-5
            or abs(q.z*q.z+q.w*q.w-1) > 1e-3):
        raise ValueError('occupancy grid must have a planar normalized map-frame origin')
    return Grid(message.info.width, message.info.height, message.info.resolution,
                tuple(message.data), (origin.position.x, origin.position.y,
                                      2*math.atan2(q.z, q.w)))


class MissionNode(Node):
    def __init__(self):
        super().__init__('carehome_mission')
        self.run_id = self.declare_parameter('run_id', uuid.uuid4().hex).value
        self.map_session_id = self.declare_parameter('map_session_id', uuid.uuid4().hex).value
        self.filename = self.declare_parameter('destinations_file', '').value
        self.required_rooms = list(self.declare_parameter('required_destinations',
                                                         ['room_1', 'room_2', 'room_3']).value)
        self.clearance = float(self.declare_parameter('clearance_m', 0.22).value)
        self.corridor_first = bool(self.declare_parameter('corridor_first', False).value)
        self.tracking_allowance = float(self.declare_parameter('tracking_allowance_m', 0.1).value)
        self.start_transition = float(self.declare_parameter('start_transition_max_m', 0.5).value)
        self.goal_tolerance = float(self.declare_parameter('goal_position_tolerance_m', 0.2).value)
        self.goal_yaw_tolerance = float(self.declare_parameter('goal_yaw_tolerance_rad', 0.4).value)
        self.sensing_turn = float(self.declare_parameter('minimum_sensing_turn_rad', 0.1).value)
        self.startup_timeout = float(self.declare_parameter('startup_timeout_s', 300.0).value)
        self.goal_timeout = float(self.declare_parameter('frontier_timeout_s', 90.0).value)
        self.exploration_timeout = float(self.declare_parameter('exploration_timeout_s', 1200.0).value)
        self.residual_readiness = ResidualReadiness(
            clearance=self.clearance,tolerance=self.goal_tolerance,
            required_rooms=self.required_rooms)
        self.localisation = ScanPoseBuffer()
        self.localisation_coherent = False
        self.last_residual_decision = None
        if (any(not math.isfinite(v) or v<0 for v in
                (self.goal_tolerance,self.goal_yaw_tolerance,self.sensing_turn))
                or not self.filename or not self.required_rooms or any(not math.isfinite(v) or v <= 0
                for v in (self.clearance, self.startup_timeout, self.goal_timeout, self.exploration_timeout))):
            raise ValueError('mission requires a destination filename, room labels and positive budgets')
        self._tree_dir = tempfile.TemporaryDirectory(prefix='carehome-exploration-')
        self.exploration_behavior_tree = write_exploration_tree(
            self._tree_dir.name, self.clearance, self.goal_tolerance, self.tracking_allowance,
            self.start_transition)
        self.controller, self.health = MissionController(), NavigationHealth()
        self.origin = self.get_clock().now().nanoseconds/1e9
        self.started_wall = time.monotonic()
        self.ownership = None
        self.delivery_origin = None
        self.grid, self.revision = None, 0
        self.runner = None
        self.validated_hash = None
        self.reload_pending = False
        self.reload_started = 0
        self.readiness_pending = None
        self.next_service_at = 0
        self.last_lease_at = 0
        self.grant_id = 'delivery/'+uuid.uuid4().hex
        self.lifecycle_pending = {}
        self.next_lifecycle_at = 0
        self.sequence = 0
        self.exploration_event_offset = 0
        self.state_key = None
        self.last_validation_error = 'destinations not configured'
        self.last_core_error = ''
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.bridge = Nav2Bridge(self.action, self._make_goal, audit=self._audit_navigation,
                                 fault=self._fault, response_timeout=15, result_timeout=180)
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(String, 'mission/tf_ownership', self._tf_authority, durable_qos(100))
        self.create_subscription(OccupancyGrid, '/map', self._map, durable_qos())
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._slam_pose, 100)
        self.create_subscription(NavigationOwnership, 'delivery/ownership', self._ownership, durable_qos())
        self.create_subscription(String,'mission/path_validation',self._path_validation,durable_qos(100))
        self.state_pub = self.create_publisher(String, 'mission/state', durable_qos())
        self.event_pub = self.create_publisher(DecisionEvent, 'mission/events', durable_qos(100))
        self.selection_pub = self.create_publisher(Costmap,'mission/selection_costmap',durable_qos(10))
        self.selection_feed = SelectionCostmap(
            self.create_client(GetCostmap,'/global_costmap/get_costmap'),
            GetCostmap.Request,self.selection_pub.publish)
        self.selection_used = None
        self.selection_pending = None
        self.preflight = CandidatePreflight(
            self.create_client(CheckExplorationPath, '/mission/check_exploration_path'),
            self._preflight_request, ActionClient(self, ComputePathToPose, 'compute_path_to_pose'),
            self._preflight_goal, self._tick, self._event)
        self.readiness_client = self.create_client(SetDeliveryReadiness, 'delivery/set_readiness')
        self.reload_client = self.create_client(Trigger, 'delivery/reload_destinations')
        self.lifecycle_clients = {name: self.create_client(GetState, name+'/get_state')
                                  for name in self.health.nodes}
        self.create_service(Trigger, 'mission/stop', self._stop)
        self.create_timer(0.5, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def _planar_pose(position, q):
        if (abs(q.x)>1e-5 or abs(q.y)>1e-5 or
                abs(q.z*q.z+q.w*q.w-1)>1e-3):
            raise ValueError('non-planar or unnormalised localisation orientation')
        pose=(position.x,position.y,2*math.atan2(q.z,q.w))
        if not all(math.isfinite(v) for v in (*pose,q.x,q.y)):
            raise ValueError('nonfinite localisation pose')
        return pose

    def _slam_pose(self, message):
        # slam.yaml defines base_frame=base_footprint. /pose is the committed
        # base pose in map, at the admitted scan stamp (not the TF publish stamp).
        try:
            if message.header.frame_id!='map':
                raise ValueError('committed SLAM pose must use map frame')
            p=message.pose.pose
            self.localisation.enqueue(seconds(message.header.stamp),
                                       self._planar_pose(p.position,p.orientation))
        except ValueError as exc:
            self.localisation.reason=str(exc)

    def _scan_odom_pose(self, stamp):
        try:
            transform=self.tf.lookup_transform('odom','base_footprint',
                Time(nanoseconds=round(stamp*1e9)))
            if abs(seconds(transform.header.stamp)-stamp)>1e-6:
                raise LookupError('odometry TF does not match scan stamp')
            return self._planar_pose(transform.transform.translation,transform.transform.rotation)
        except TransformException as exc:
            raise LookupError(str(exc)) from exc

    def _elapsed(self):
        return max(0.0, self.get_clock().now().nanoseconds/1e9-self.origin)

    def _preflight_request(self, path=None):
        request=CheckExplorationPath.Request()
        request.clearance=self.clearance;request.tracking_allowance=self.tracking_allowance
        request.stop_tolerance=self.goal_tolerance;request.transition_limit=self.start_transition
        if path is not None:request.path=path
        return request

    def _preflight_goal(self, candidate):
        goal=ComputePathToPose.Goal();goal.goal.header.frame_id='map'
        goal.goal.header.stamp=self.get_clock().now().to_msg()
        goal.goal.pose.position.x=candidate.x;goal.goal.pose.position.y=candidate.y
        goal.goal.pose.orientation.z=math.sin(candidate.yaw/2)
        goal.goal.pose.orientation.w=math.cos(candidate.yaw/2)
        goal.planner_id='GridBased';goal.use_start=False
        return goal

    def _fault(self, reason):
        self.last_core_error = reason
        self.controller.stop(reason)
        self.bridge.cancel_for_shutdown()

    def _path_validation(self, message):
        try:details=json.loads(message.data)
        except (ValueError,TypeError):return
        if self.runner is not None and self.runner.admission_rejected(details):
            goal=self.runner.current[1]
            self._event('initial_endpoint_deferred',{
                'reason':details['reason'],'goal_stamp':details['goal_stamp'],
                'path_stamp':details.get('path_stamp'),
                'pose_key':goal.pose_key,'start_evidence':goal.start_evidence,
                'request_id':self.runner.current[0]})

    def _map(self, message):
        try:
            self.grid = grid_from_message(message)
            self.revision += 1
            self.health.observe('map', seconds(message.header.stamp), time.monotonic())
        except ValueError as exc:
            self.controller.stop(str(exc))

    def _scan(self, message):
        if message.header.frame_id == 'base_scan' and any(
                math.isfinite(v) and message.range_min <= v <= message.range_max
                for v in message.ranges):
            self.health.observe('scan', seconds(message.header.stamp), time.monotonic())

    def _odom(self, message):
        if message.header.frame_id == 'odom' and message.child_frame_id == 'base_footprint':
            self.health.observe('odom', seconds(message.header.stamp), time.monotonic())

    def _tf_authority(self, message):
        # Jazzy rclpy metadata omits publisher_gid. The existing C++ observer
        # supplies the actual rmw GID without publishing any transforms itself.
        try:
            self.health.observe_tf_record(json.loads(message.data))
        except (TypeError, ValueError):
            pass

    def _ownership(self, message):
        if message.run_id != self.run_id:
            return
        origin = seconds(message.clock_origin)
        if (self.ownership is not None and origin == self.delivery_origin
                and message.timestamp < self.ownership.timestamp):
            return
        if self.delivery_origin is not None and origin != self.delivery_origin:
            self.controller.stop('delivery process restarted; reconcile old navigation')
        self.delivery_origin = origin
        self.ownership = message
        if message.ready and message.ownership_id != self.grant_id:
            self.controller.stop('unexpected delivery navigation owner')
        self.health.observe('delivery', origin+message.timestamp, time.monotonic())

    def _make_goal(self, attempt):
        pose = self.runner.destinations.poses[attempt.destination_id]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose.x), float(pose.y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose.yaw/2), math.cos(pose.yaw/2)
        goal.behavior_tree = self.exploration_behavior_tree
        current=getattr(self.runner,'current',None)
        candidate=current[1] if current else None
        if current:self.runner.goal_stamp=seconds(goal.pose.header.stamp)
        self._event('exploration_goal_pose', {
            'frame': 'map', 'pose': [pose.x, pose.y, pose.yaw],
            'map_revision': self.revision, 'map_stamp': self.health.observations['map'][0],
            'behavior_tree': goal.behavior_tree,
            'selection_costmap_stamp': (self.selection_used.stamp
                                       if getattr(self,'selection_used',None) else None),
            'candidate_evidence': candidate.evidence if candidate else '',
            'candidate_pose_key': list(candidate.pose_key) if candidate else [],
            'candidate_refined': candidate.refined if candidate else False,
            'sensing_evidence': candidate.sensing_evidence if candidate else '',
            'frontier': list(candidate.frontier) if candidate else [],
            'start_evidence':candidate.start_evidence if candidate else '',
        }, attempt.request_id, attempt.attempt_id)
        return goal

    def _poll_lifecycle(self, steady):
        if steady < self.next_lifecycle_at:
            return
        self.next_lifecycle_at = steady+1.0
        for name, client in self.lifecycle_clients.items():
            if name in self.lifecycle_pending or not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            self.lifecycle_pending[name] = (future, steady)
            def done(completed, name=name):
                self.lifecycle_pending.pop(name, None)
                try:
                    self.health.lifecycle(name, completed.result().current_state.id, time.monotonic())
                except Exception:
                    self.health.lifecycle(name, 0, time.monotonic())
            future.add_done_callback(done)
        for name, (future, started) in list(self.lifecycle_pending.items()):
            if steady-started > 3:
                future.cancel()

    def _validate_destinations(self):
        try:
            content = Path(self.filename).read_bytes()
            registry = DestinationRegistry.from_dict(json.loads(content))
            if registry.map_session_id != self.map_session_id:
                raise ValueError('room labels belong to another SLAM session')
            if not set(self.required_rooms).issubset(registry.poses):
                raise ValueError('label required rooms in RViz before handover')
            if self.grid is None or any(not self.grid.clear(p.x, p.y, self.clearance)
                                        for p in registry.poses.values()):
                raise ValueError('destination footprint not in clear known free space')
            if (self.controller.outcome in ('COMPLETE','READY_FOR_DELIVERY_WITH_RESIDUALS') and
                    self.controller.phase != 'DELIVERING'):
                if not self.localisation_coherent:
                    raise ValueError('current scan-time localisation certificate unavailable or incoherent')
                snapshot=self.selection_used
                now=self.get_clock().now().nanoseconds/1e9
                if snapshot is None or not -.5<=now-snapshot.stamp<=2.:
                    raise ValueError('waiting for fresh dual-grid route validation before handover')
                tr=self.tf.lookup_transform('map','base_footprint',Time()).transform.translation
                # Reload/service latency may span new maps. Revalidate the full
                # certificate, not only labels/routes, until ownership is granted.
                decision=self.residual_readiness.assess(self.grid,snapshot.grid,(tr.x,tr.y),
                    {name:(registry.poses[name].x,registry.poses[name].y)
                     for name in self.required_rooms},self._elapsed())
                if not decision.ready:raise ValueError(decision.reason)
            self.last_validation_error = ''
            return hashlib.sha256(content).hexdigest()
        except (OSError, ValueError, TypeError, KeyError, TransformException) as exc:
            self.last_validation_error = str(exc)
            return None

    def _reload(self, fingerprint):
        if self.reload_pending or not self.reload_client.service_is_ready():
            return
        self.reload_pending = True
        self.reload_started = time.monotonic()
        future = self.reload_client.call_async(Trigger.Request())
        def done(completed):
            self.reload_pending = False
            try:
                response = completed.result()
                if (response.success and json.loads(response.message)['sha256'] == fingerprint
                        and fingerprint == self._validate_destinations()):
                    self.validated_hash = fingerprint
                elif not response.success:
                    self.last_validation_error = response.message
            except Exception as exc:
                self.last_validation_error = str(exc)
        future.add_done_callback(done)

    def _readiness(self, ready):
        steady = time.monotonic()
        if (self.readiness_pending is not None or self.ownership is None
                or steady < self.next_service_at or not self.readiness_client.service_is_ready()):
            return
        request = SetDeliveryReadiness.Request()
        fields = request.readiness
        fields.run_id = self.run_id
        fields.timestamp = max(0.0, self.get_clock().now().nanoseconds/1e9-self.delivery_origin-0.15)
        fields.phase = 'DELIVERING' if ready else 'STOPPED'
        fields.ready, fields.owner = ready, 'DELIVERY' if ready else 'NONE'
        fields.ownership_id = self.grant_id if ready else self.ownership.ownership_id
        fields.map_session_id = self.map_session_id if ready else self.ownership.map_session_id
        fields.reason = ('exploration '+self.controller.outcome+' and validated navigation'
                         if ready else self.controller.reason)
        self.next_service_at = steady+0.5
        self.last_lease_at = steady
        initial_grant = ready and self.controller.phase == 'GRANTING'
        future = self.readiness_client.call_async(request)
        self.readiness_pending = (future, steady, initial_grant)
        def done(completed):
            self.readiness_pending = None
            try:
                response = completed.result()
                if response.accepted:
                    # Service acceptance is an authoritative readiness snapshot;
                    # an older queued ownership heartbeat must not revoke it.
                    self.ownership.ready = ready
                    self.ownership.quiescent = response.quiescent
                    self.ownership.timestamp = response.timestamp
                    self.ownership.ownership_id = response.ownership_id
                    self.ownership.map_session_id = response.map_session_id
                if initial_grant:
                    # Acceptance transfers authority at the receiver. Recheck
                    # before exposing DELIVERING: callbacks may have changed
                    # routes/labels/health while the service was in flight.
                    current_valid = (not response.accepted or (
                        self.localisation_coherent and self.action.server_is_ready()
                        and not self.health.check(self.get_clock().now().nanoseconds/1e9,
                                                  time.monotonic())
                        and bool(self.validated_hash)
                        and self._validate_destinations() == self.validated_hash))
                    self.controller.grant_response(response.accepted)
                    if response.accepted and not current_valid:
                        self.controller.stop('readiness changed during grant; revoke accepted ownership')
                elif ready and not response.accepted:
                    self.controller.stop('readiness lease renewal rejected: '+response.reason)
                if not response.accepted:
                    self._event('staff_alert', {'reason': response.reason})
            except Exception as exc:
                # Unknown service outcome is not proof of release. Keep reconciling.
                self.controller.stop('readiness transport error: '+str(exc))
                # A transport exception is not a definitive rejection. If this
                # was the first grant, retain its pending-ownership latch for
                # external reconciliation; never assert a safe transfer.
        future.add_done_callback(done)

    def _stop(self, request, response):
        self.controller.stop('operator requested mission stop')
        response.success = True
        response.message = 'stop requested; wait for mission/state phase STOPPED before shutdown'
        return response

    def _event(self, event_type, details, request_id='', attempt_id=''):
        self.sequence += 1
        message = DecisionEvent()
        message.schema_version, message.run_id, message.source = 1, self.run_id, 'mission'
        message.sequence, message.timestamp = self.sequence, self._elapsed()
        message.event_type, message.details_json = event_type, json.dumps(details, allow_nan=False)
        message.request_id, message.attempt_id = request_id, attempt_id
        self.event_pub.publish(message)

    def _audit_navigation(self, event_type, attempt, details):
        self._event(event_type, details, attempt.request_id, attempt.attempt_id)

    def _tick(self):
        try:
            self._step()
        except Exception as exc:
            self._fault('mission adapter fault: '+str(exc))
            self.get_logger().error(self.last_core_error)

    def _step(self):
        now, steady = self.get_clock().now().nanoseconds/1e9, time.monotonic()
        self.health.clock(now, steady)
        self._poll_lifecycle(steady)
        position = None
        robot_yaw = None
        live_correction = None
        try:
            transform = self.tf.lookup_transform('map', 'base_footprint', Time())
            odom = self.tf.lookup_transform('map', 'odom', Time())
            t,q=odom.transform.translation,odom.transform.rotation
            live_correction=(t.x,t.y,2*math.atan2(q.z,q.w))
            position = (transform.transform.translation.x, transform.transform.translation.y)
            rotation=transform.transform.rotation
            robot_yaw=2*math.atan2(rotation.z,rotation.w)
            if all(math.isfinite(v) for v in position):
                self.health.observe('tf', min(seconds(transform.header.stamp), seconds(odom.header.stamp)), steady)
        except TransformException:
            pass
        health_reason = self.last_core_error or self.health.check(now, steady)
        healthy = not health_reason and self.action.server_is_ready() and position is not None
        if not healthy and not health_reason:
            health_reason = 'NavigateToPose server or map-frame robot pose unavailable'
        if self.controller.phase == 'WAITING' and steady-self.started_wall > self.startup_timeout:
            self.controller.stop('startup timeout: '+health_reason)
        if self.runner is not None:
            self.bridge.check_timeouts()
        if self.reload_pending and steady-self.reload_started > 5:
            self.controller.stop('destination reload service timed out')
        updates=self.localisation.drain(self._scan_odom_pose,now)
        self.localisation_coherent=self.localisation.coherent(live_correction)
        correction=self.localisation.correction
        if updates:
            self._event('localisation_consistency',dict(scan_stamp=self.localisation.estimate.stamp,
                innovation=correction,coherent=self.localisation_coherent,samples=len(updates),
                reason=self.localisation.reason))
        if (self.controller.phase in ('EXPLORING','DRAINING_EXPLORATION',
                                      'WAITING_DESTINATIONS','GRANTING') and
                self.grid is not None and position is not None and correction is not None):
            self.residual_readiness.observe(self._elapsed(),self.grid,position,correction,
                healthy=healthy and self.localisation_coherent,
                scan_fresh=not bool(health_reason))
        if (self.controller.outcome in ('COMPLETE','READY_FOR_DELIVERY_WITH_RESIDUALS') and
                self.controller.phase in ('DRAINING_EXPLORATION','WAITING_DESTINATIONS','GRANTING')):
            try:
                current=self.selection_feed.poll(now,steady)
                if current is not None:self.selection_used=current
            except RuntimeError as exc:
                self.controller.stop('handover route evidence unavailable: '+str(exc))
        if self.controller.phase == 'EXPLORING' and healthy:
            # Record a goal that has just ended BEFORE the survey below, so the
            # survey and the candidate preflight already see its cooldown and
            # deferral. Otherwise they could plan that same goal again at once.
            # runner.tick() further down is still safe: it records nothing twice.
            self.runner.reconcile()
            # The runner ignores map choices until the reserved goal is terminal.
            # Repeated full-grid floods here starve /clock and sensor callbacks
            # as the map grows. Health/deadline checks still run every tick.
            view=None
            if self.runner.needs_survey:
                try:
                    state=(self.preflight.state(now,steady) if self.selection_pending is None else None)
                    snapshot=(self.selection_feed.poll(now,steady)
                              if self.selection_pending is None and state is not None else None)
                except RuntimeError as exc:
                    self.runner.outcome,self.runner.reason='FAILED',str(exc)
                    self.runner.stop();snapshot=None
                if snapshot is not None:
                    started=time.monotonic();self.selection_used=snapshot
                    view=survey(self.grid,position,master=snapshot.grid,clearance=self.clearance,
                                corridor_first=self.corridor_first,
                                goal_tolerance=self.goal_tolerance,
                                tracking_allowance=self.tracking_allowance,
                                start_transition_m=self.start_transition,
                                remaining_transition_m=state.remaining,start_admission=state,
                                robot_yaw=robot_yaw,yaw_tolerance=self.goal_yaw_tolerance,
                                sensing_turn=self.sensing_turn)
                    self._event('frontier_survey',{
                        'map_revision':self.revision,'map_stamp':self.health.observations['map'][0],
                        'costmap_stamp':snapshot.stamp,'duration_s':time.monotonic()-started,
                        'frontier_cells':view.frontier_cells,'start_valid':view.start_valid,
                        'robot_pose':[position[0],position[1],robot_yaw],
                        'candidate_count':len(view.goals),'rejections':dict(view.rejections),
                        'remaining_transition_m':state.remaining,'transition_epoch':state.epoch,
                        'blocked_start':view.blocked_start,'stopping_allowance':state.stopping_allowance,
                        'transition_episode':state.episode,
                        'candidates':[{'pose':[g.x,g.y,g.yaw],'pose_key':g.pose_key,
                                       'refined':g.refined,'sensing_evidence':g.sensing_evidence,
                                       'narrow':g.narrow,'look_in':g.look_in,
                                       'path_length':g.path_length,
                                       'region_attempts':self.runner.policy.attempts.get(g.key,0),
                                       'frontier':g.frontier,'evidence':g.evidence,
                                       'start_evidence':g.start_evidence} for g in view.goals]})
                    fingerprint=self._validate_destinations()
                    labels={}
                    if fingerprint:
                        registry=DestinationRegistry.from_file(self.filename)
                        labels={name:(registry.poses[name].x,registry.poses[name].y)
                                for name in self.required_rooms}
                    decision=self.residual_readiness.assess(self.grid,snapshot.grid,position,
                        labels,self._elapsed(),labels_valid=bool(fingerprint))
                    if not self.localisation_coherent:
                        decision=replace(decision,ready=False,reason='waiting for coherent scan-time localisation',
                            details={**decision.details,'localisation_pairing_reason':self.localisation.reason})
                    if view.blocked_start:
                        decision=replace(decision,ready=False,reason=view.blocked_start,details={**decision.details,'start_admission_blocked':True})
                    self.last_residual_decision=decision
                    self._event('residual_readiness_assessment',dict(
                        ready=decision.ready,reason=decision.reason,map_revision=self.revision,
                        localisation_coherent=self.localisation_coherent,
                        localisation_scan_stamp=self.localisation.estimate.stamp,
                        map_stamp=self.health.observations['map'][0],costmap_stamp=snapshot.stamp,
                        manual_labels_sha256=fingerprint,**decision.details))
                    # A blocked execution start cannot use a plateau/labels to
                    # bypass admission. All existing readiness rules still apply
                    # once a current start certificate permits movement.
                    if not view.blocked_start:self.runner.finish_readiness(decision)
                    # No navigation attempt is charged until the full native
                    # connector and suffix have a current certificate.
                    context=(hash(self.grid),hash(snapshot.grid),self.grid.cell(*position),
                             state.epoch,state.episode)
                    self.selection_pending=(view,context)
                    view=None
                if self.selection_pending is not None and not self.runner.stopped:
                    raw,context=self.selection_pending
                    try:
                        view=self.preflight.filter(raw,context,self.runner.policy,now,steady,
                                                   policy_now=self._elapsed())
                    except RuntimeError as exc:
                        self.runner.outcome,self.runner.reason='PARTIAL',str(exc)
                        self.runner.stop()
                    if view is not None:self.selection_pending=None
            self.runner.tick(view, self.revision)
            if view is not None and self.runner.last_choice is not None:
                choice=self.runner.last_choice
                self._event('frontier_choice',{'status':choice.status,'reason':choice.reason,
                    'attempted_bins':len(self.runner.policy.attempts),
                    'deferred_poses':len(self.runner.policy.deferred),
                    'attempted_poses':len(self.runner.policy.pose_attempts),
                    'attempts_total':self.runner.policy.total_attempts,
                    'work_limit':self.runner.policy.work_limit,
                    'initial_endpoint_deferrals':len(self.runner.policy.initial_failures)})
            if self.runner.outcome:
                if view is None:
                    view = survey(self.grid, position, clearance=self.clearance,
                                  corridor_first=self.corridor_first,
                                  goal_tolerance=self.goal_tolerance,
                                  tracking_allowance=self.tracking_allowance,
                                  start_transition_m=self.start_transition)
                self.controller.exploration_finished(self.runner.outcome)
                self._event('exploration_finished', {'outcome': self.runner.outcome,
                            'reason': self.runner.reason, 'residual_frontier_cells': view.frontier_cells,
                            'readiness_evidence':(self.last_residual_decision.details
                                                  if self.last_residual_decision else None)})
        fingerprint = self._validate_destinations()
        if (self.controller.outcome in ('COMPLETE','READY_FOR_DELIVERY_WITH_RESIDUALS') and
                self.controller.phase in ('DRAINING_EXPLORATION','WAITING_DESTINATIONS','GRANTING')):
            # Incoherent current evidence withholds validation/grant. It is
            # not a permanent failure merely because SLAM is committing a scan.
            if self.controller.phase=='GRANTING' and (not healthy or not fingerprint or
                    fingerprint!=self.validated_hash or self.controller._stopping):
                reason='health, labels or routes lost before delivery grant'
                if self.readiness_pending is None:self.controller.withdraw_unsent_grant(reason)
                else:self.controller.stop(reason)  # reconcile a possibly accepted grant
        if (self.controller.phase in ('WAITING_DESTINATIONS', 'DRAINING_EXPLORATION')
                and fingerprint and fingerprint != self.validated_hash):
            self._reload(fingerprint)
        ownership = self.ownership
        actions = self.controller.step(
            healthy=healthy, exploration_quiescent=self.runner is None or self.runner.quiescent,
            delivery_ready=bool(ownership and ownership.ready),
            delivery_quiescent=bool(ownership and ownership.quiescent and not ownership.reason),
            destinations_valid=bool(fingerprint and fingerprint == self.validated_hash))
        for action in actions:
            if action == 'START_EXPLORATION':
                self.runner = ExplorationRunner(self.bridge, self._elapsed, self.run_id,
                                                self.map_session_id, goal_timeout_s=self.goal_timeout,
                                                timeout_s=self.exploration_timeout)
                self.bridge.manager = self.runner.manager
            elif action == 'STOP_EXPLORATION':
                self.runner.stop()
            elif action == 'GRANT_DELIVERY':
                self._readiness(True)
            elif action == 'REVOKE_DELIVERY':
                self._readiness(False)
        if (self.controller.phase == 'GRANTING' and self.readiness_pending is None
                and healthy and fingerprint and fingerprint==self.validated_hash):
            self._readiness(True)
        if (self.controller.phase == 'DELIVERING' and healthy and self.localisation_coherent
                and fingerprint == self.validated_hash and steady-self.last_lease_at >= 1.0):
            self._readiness(True)
        if self.readiness_pending and steady-self.readiness_pending[1] > 5:
            self.controller.stop('readiness service timed out; awaiting reconciliation')
            # Do not cancel the future: its late result determines ownership.
        if self.runner is not None:
            for event in self.runner.manager.events[self.exploration_event_offset:]:
                self._event('exploration_'+event['event_type'], event['details'],
                            event['request_id'] or '', event['attempt_id'] or '')
            self.exploration_event_offset = len(self.runner.manager.events)
        # Why the latest readiness check said "not ready" (for example a room
        # label too close to a wall), so an operator can see it while exploring,
        # and after a stop (TIMEOUT, PARTIAL, FAILED) as the reason handover
        # never came. Empty before the first check, when the latest check passed,
        # and after exploration COMPLETE: the check only runs while exploring,
        # so its last reason would be out of date (destinations explains the wait).
        # It is only reported here: no decision reads it.
        decision = (None if self.controller.outcome in ('COMPLETE', 'READY_FOR_DELIVERY_WITH_RESIDUALS')
                    else self.last_residual_decision)
        state = dict(run_id=self.run_id, map_session_id=self.map_session_id,
                     phase=self.controller.phase, exploration_outcome=self.controller.outcome,
                     reason=self.controller.reason, health=health_reason,
                     destinations=self.last_validation_error, navigation_quiescent=(
                         (self.runner is None or self.runner.quiescent)
                         and bool(ownership and ownership.quiescent)),
                     clock_origin=self.origin,
                     last_readiness_rejection=(decision.reason if decision is not None
                                               and not decision.ready else ''))
        self.state_pub.publish(String(data=json.dumps(state)))
        # last_readiness_rejection is left out of this key on purpose. It can
        # change on every survey, and the mission_state event and log line should
        # still be sent only when phase, reason, health or destinations change.
        key = (state['phase'], state['reason'], state['health'], state['destinations'])
        if key != self.state_key:
            self.state_key = key
            self.get_logger().info(json.dumps(state))
            self._event('mission_state', state)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode()
    shutdown_at = None
    def stop_signal(signum, frame):
        nonlocal shutdown_at
        node.controller.stop('shutdown requested')
        if shutdown_at is None:
            shutdown_at = time.monotonic()+10.0
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if shutdown_at is not None:
                if node.controller.phase == 'STOPPED':
                    return 0
                if time.monotonic() >= shutdown_at:
                    node.get_logger().error('shutdown reconciliation incomplete; navigation slot not released')
                    return 1
    finally:
        node.bridge.cancel_for_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

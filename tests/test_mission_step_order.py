"""Run the real MissionNode._step without ROS. Synthetic transport, not navigation evidence.

mission_node.py imports ROS at the top, so it is loaded here with small
stand-ins for the ROS modules (only while loading; sys.modules is put back
afterwards). These tests therefore also run on a laptop without ROS.

Real: the mission step, mission controller, exploration runner and policy,
candidate preflight, readiness check and Nav2 bridge.
Fake: the ROS transport (action client, services, TF, clocks), and the frontier
survey, which returns a fixed set of stand-off goals so each test controls
exactly which goals exist.
"""
from concurrent.futures import Future
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import types
from types import SimpleNamespace as S
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/carehome_navigation'))
sys.path.insert(0, str(ROOT/'ros2_ws/src/carehome_task_manager'))
from carehome_navigation.exploration import FrontierGoal, Survey
from carehome_navigation.localisation import ScanPoseBuffer
from carehome_navigation.mission import MissionController
from carehome_navigation.preflight import CandidatePreflight
from carehome_navigation.readiness import ResidualReadiness
from carehome_navigation.selection import CostmapSnapshot
from carehome_task_manager.nav2_bridge import Nav2Bridge
from task_manager.mocks import ManualClock
from tests.test_exploration import room
from tests.test_ros_boundary import FakeClient, FakeHandle

MISSION_NODE = ROOT/'ros2_ws/src/carehome_navigation/carehome_navigation/mission_node.py'
ROS_MODULES = (
    'rclpy', 'rclpy.action', 'rclpy.clock', 'rclpy.node', 'rclpy.qos', 'rclpy.signals',
    'rclpy.time', 'carehome_interfaces', 'carehome_interfaces.msg', 'carehome_interfaces.srv',
    'lifecycle_msgs', 'lifecycle_msgs.srv', 'nav2_msgs', 'nav2_msgs.action', 'nav2_msgs.msg',
    'nav2_msgs.srv', 'nav_msgs', 'nav_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg',
    'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg', 'std_srvs', 'std_srvs.srv',
    'tf2_ros', 'carehome_task_manager.node')


class RosStandIn:
    """Any ROS class or message: it keeps the fields it is given, e.g. String(data=...)."""
    def __init__(self, *args, **fields):
        self.__dict__.update(fields)


class RosModuleStandIn(types.ModuleType):
    """A ROS module in which every name is a new RosStandIn class."""
    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = type(name, (RosStandIn,), {})
        setattr(self, name, value)
        return value


def load_mission_node():
    """Load mission_node.py under a private name, with ROS stand-ins only while loading.

    The module is not registered under its real name and every sys.modules entry
    is put back, so tests that need real ROS still get real ROS (or still skip).
    """
    stand_ins = {name: RosModuleStandIn(name) for name in ROS_MODULES}
    stand_ins['tf2_ros'].TransformException = type('TransformException', (Exception,), {})
    saved = {name: sys.modules[name] for name in ROS_MODULES if name in sys.modules}
    sys.modules.update(stand_ins)
    try:
        spec = importlib.util.spec_from_file_location(
            'carehome_navigation._mission_node_without_ros', MISSION_NODE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for name in ROS_MODULES:
            if name in saved:
                sys.modules[name] = saved[name]
            else:
                sys.modules.pop(name, None)
    return module


def done(value):
    future = Future()
    future.set_result(value)
    return future


def transform(x, y):
    return S(header=S(stamp=S(sec=10, nanosec=0)),
             transform=S(translation=S(x=x, y=y, z=0.), rotation=S(x=0., y=0., z=0., w=1.)))


class FakeTf:
    """map->odom is the identity and the robot stands still at `position`."""
    def __init__(self, position):
        self.position = position

    def lookup_transform(self, parent, child, time):
        return transform(0., 0.) if child == 'odom' else transform(*self.position)


class FakePathCheck:
    """/mission/check_exploration_path: every reply is a fresh, accepted certificate."""
    def __init__(self, clock):
        self.clock = clock

    def service_is_ready(self):
        return True

    def call_async(self, request):
        now = self.clock()
        return done(S(valid=True, accepted=True, reason='', epoch='epoch', episode=1,
                      stamp=now, odom_stamp=now, remaining=.5, stopping_allowance=.05,
                      path=S(poses=[1, 2])))


class FakePlanner:
    """compute_path_to_pose: records each goal it is asked to plan and finds a path."""
    def __init__(self):
        self.goals = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        self.goals.append(goal)
        result = S(status=4, result=S(error_code=0, path=S(poses=[1, 2])))
        return done(S(accepted=True, get_result_async=lambda: done(result),
                      cancel_goal_async=lambda: done(None)))


class SettledLocalisation:
    """A committed scan-time pose that agrees with live TF, as after SLAM has settled."""
    reason = ''
    correction = (0., 0., 0.)
    estimate = S(stamp=10.)

    def drain(self, lookup, now):
        return []

    def coherent(self, live_transform):
        return True


class MissionHarness:
    """A MissionNode built without ROS. Call step() to run one real _step()."""
    position = (0.8, 1.0)

    def __init__(self, module, view, *, labels=None, localisation=None):
        self.ros_time, self.steady = ManualClock(10.), ManualClock(100.)
        # Time stands still unless a test advances it: in the real node every
        # service or action reply wakes _tick at once.
        module.time = S(monotonic=self.steady)
        module.survey = lambda *args, **kwargs: view
        self.events, self.states = [], []
        self.directory = tempfile.TemporaryDirectory()
        # Without `labels` there is no labels file, as before anyone has labelled
        # a room, so readiness can never pass and exploration keeps going.
        filename = Path(self.directory.name)/'labels.json'
        if labels is not None:
            filename.write_text(json.dumps({
                'map_session_id': 'session', 'frame_id': 'map', 'test_fixture': False,
                'provenance': 'synthetic label for a unit test',
                'destinations': {name: dict(x=x, y=y, yaw=0.) for name, (x, y) in labels.items()}}))
        grid = room()
        node = object.__new__(module.MissionNode)
        node.run_id, node.map_session_id, node.filename = 'run', 'session', str(filename)
        node.required_rooms = ['room_1']
        node.clearance, node.tracking_allowance, node.start_transition = .22, .1, .5
        node.corridor_first = False  # the TurtleBot setting (robots.json)
        node.goal_tolerance, node.goal_yaw_tolerance, node.sensing_turn = .2, .4, .1
        node.startup_timeout, node.goal_timeout, node.exploration_timeout = 300., 90., 1200.
        node.residual_readiness = ResidualReadiness(clearance=.22, tolerance=.2,
                                                    required_rooms=['room_1'])
        node.localisation = localisation or ScanPoseBuffer()
        node.localisation_coherent = False
        node.last_residual_decision = None
        node.controller = MissionController()
        node.health = S(clock=lambda now, steady: None, check=lambda now, steady: '',
                        observe=lambda *args: None, observations={'map': (10., 0.)})
        node.origin, node.started_wall = 0., self.steady()
        node.ownership = S(ready=False, quiescent=True, reason='')
        node.delivery_origin = 0.
        node.grid, node.revision = grid, 1
        node.runner = None
        node.validated_hash = None
        # No delivery node is running: its services are never ready.
        node.reload_client = node.readiness_client = S(service_is_ready=lambda: False)
        node.reload_pending, node.reload_started = False, 0
        node.readiness_pending = None
        node.next_service_at = node.last_lease_at = 0
        node.grant_id = 'delivery/grant'
        node.lifecycle_pending, node.lifecycle_clients, node.next_lifecycle_at = {}, {}, 0
        node.sequence = node.exploration_event_offset = 0
        node.state_key = None
        node.last_validation_error = 'destinations not configured'
        node.last_core_error = ''
        self.client = FakeClient()
        node.action = S(server_is_ready=lambda: True)
        # The real _make_goal builds a ROS message; the request id is enough here.
        node.bridge = Nav2Bridge(self.client, lambda attempt: attempt.destination_id,
                                 steady_clock=self.steady)
        node.tf = FakeTf(self.position)
        node.state_pub = S(publish=lambda message: self.states.append(json.loads(message.data)))
        node.event_pub = S(publish=lambda message: self.events.append(
            (message.event_type, json.loads(message.details_json))))
        node.selection_feed = S(poll=lambda now, steady: CostmapSnapshot(grid, now, steady))
        node.selection_used = node.selection_pending = None
        self.planner = FakePlanner()
        # In the node a reply wakes _tick; here the tests call step() themselves.
        node.preflight = CandidatePreflight(
            FakePathCheck(self.ros_time), lambda path=None: S(path=path), self.planner,
            lambda goal: goal, lambda: None, node._event)
        node.get_clock = lambda: S(now=lambda: S(nanoseconds=round(self.ros_time()*1e9)))
        node.get_logger = lambda: S(info=lambda text: None, error=lambda text: None)
        self.node = node

    def close(self):
        self.directory.cleanup()

    def step(self):
        self.node._step()

    def advance(self, seconds):
        self.ros_time.advance(seconds)
        self.steady.advance(seconds)

    def choices(self):
        return [details for kind, details in self.events if kind == 'frontier_choice']


class MissionStepTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_mission_node()

    def harness(self, view, **options):
        mission = MissionHarness(self.module, view, **options)
        self.addCleanup(mission.close)
        mission.step()  # WAITING -> EXPLORING: the real controller starts the runner
        self.assertEqual(mission.node.controller.phase, 'EXPLORING')
        self.assertIsNotNone(mission.node.runner)
        return mission


# Two stand-offs for the same frontier, in the same 0.5 m region. G is closer,
# so it stays first in line even after it has been tried once.
G = FrontierGoal(1.35, 1.05, 0., .5, 'evidence-g', (27, 21, 18), start_evidence='start')
H = FrontierGoal(1.35, .75, 0., .8, 'evidence-h', (27, 21, 18), start_evidence='start')
TWO_STAND_OFFS = Survey(18, (G, H), True, dual_grid=True)


class EndedGoalOrderTests(MissionStepTestCase):
    """Catches recording the ended goal only after the survey and preflight have used it."""

    def send_next_goal(self, mission, limit=8):
        """Step until the runner sends a goal. Fails if the deferred timer starts first."""
        runner = mission.node.runner
        sent = len(mission.client.sent)
        for _ in range(limit):
            mission.step()
            self.assertIsNone(runner.policy.deferred_since,
                              'deferred timer started while a goal was still attemptable')
            if len(mission.client.sent) > sent:
                # The goal sent to Nav2 is the runner's newly reserved goal.
                self.assertEqual(mission.client.sent[-1][0], runner.current[0])
                return runner.current[1]
        self.fail('no goal was sent')

    def test_ended_goal_is_not_planned_again_and_deferred_timer_does_not_start(self):
        self.assertEqual(G.key, H.key)
        mission = self.harness(TWO_STAND_OFFS)
        runner = mission.node.runner
        self.assertEqual(self.send_next_goal(mission), G)
        self.assertEqual(mission.planner.goals, [G])
        # Nav2 accepts G and aborts it 0.3 s later (for example the plan is
        # rejected at once). The last start certificate is still fresh, so the
        # very next step surveys again.
        handle = FakeHandle()
        mission.client.sent[-1][1].set_result(handle)
        mission.advance(.3)
        handle.result.set_result(S(status=6, result=S(error_code=0, error_msg='')))
        self.assertTrue(runner.quiescent)
        choices_before = len(mission.choices())
        self.assertEqual(self.send_next_goal(mission), H)
        # G was recorded before the survey: it is cooling down and not planned again.
        self.assertEqual(mission.planner.goals, [G, H])
        self.assertAlmostEqual(runner.policy.eligible[G.pose_key], 10.3+runner.policy.retry_s)
        self.assertEqual(runner.policy.deferred[G.pose_key], G.evidence)
        self.assertEqual([c['status'] for c in mission.choices()[choices_before:]], ['GOAL'])
        self.assertEqual(runner.policy.total_attempts, 2)

    def test_goal_ending_while_survey_waits_for_a_new_certificate_is_unchanged(self):
        # The common case: the goal took longer than the 1 s certificate, so the
        # first step after it ends only asks for a new one. The goal is recorded
        # in that step, exactly as tick() did before.
        mission = self.harness(TWO_STAND_OFFS)
        runner = mission.node.runner
        self.assertEqual(self.send_next_goal(mission), G)
        handle = FakeHandle()
        mission.client.sent[-1][1].set_result(handle)
        mission.advance(20.)
        handle.result.set_result(S(status=4, result=S(error_code=0, error_msg='')))
        surveys = sum(kind == 'frontier_survey' for kind, _ in mission.events)
        mission.step()
        self.assertEqual(sum(kind == 'frontier_survey' for kind, _ in mission.events), surveys)
        self.assertIsNone(runner.current)
        self.assertAlmostEqual(runner.policy.eligible[G.pose_key], 30.+runner.policy.retry_s)
        self.assertEqual(self.send_next_goal(mission), H)
        self.assertEqual(mission.planner.goals, [G, H])


class ReadinessRejectionStateTests(MissionStepTestCase):
    """mission/state reports why readiness keeps saying no, without changing anything."""

    def run_until_assessed(self, labels):
        mission = self.harness(TWO_STAND_OFFS, labels=labels, localisation=SettledLocalisation())
        for _ in range(3):
            mission.step()
            if mission.node.last_residual_decision is not None:
                return mission
        self.fail('readiness was never assessed')

    def test_label_too_close_to_a_wall_is_reported_while_exploring(self):
        # 0.3 m from the wall: clear for the 0.22 m robot, so the label is
        # accepted, but too close for the 0.42 m stopping disk readiness needs.
        mission = self.run_until_assessed({'room_1': (.4, 1.)})
        state = mission.states[-1]
        assessments = [d for kind, d in mission.events if kind == 'residual_readiness_assessment']
        self.assertFalse(assessments[-1]['ready'])
        self.assertIn('room_1 destination stopping disk', state['last_readiness_rejection'])
        self.assertEqual(state['last_readiness_rejection'], assessments[-1]['reason'])
        # Before this field nothing in mission/state explained the wait.
        self.assertEqual((state['phase'], state['reason'], state['destinations']),
                         ('EXPLORING', '', ''))
        # Reporting it changes no decision: exploration simply carries on.
        self.assertEqual(mission.node.runner.outcome, '')
        self.assertFalse(mission.node.runner.stopped)
        # The first states, before any readiness check, report no rejection.
        self.assertEqual(mission.states[0]['last_readiness_rejection'], '')
        # mission_state events still only follow phase/reason/health/destinations.
        self.assertEqual(sum(kind == 'mission_state' for kind, _ in mission.events), 1)

    def test_rejection_is_not_reported_after_exploration_completes(self):
        # The check only runs while exploring; after COMPLETE its last reason is
        # stale, and destinations explains the wait for labels instead.
        mission = self.run_until_assessed({'room_1': (.4, 1.)})
        self.assertNotEqual(mission.states[-1]['last_readiness_rejection'], '')
        mission.node.controller.exploration_finished('COMPLETE')
        mission.step()
        self.assertNotEqual(mission.states[-1]['phase'], 'EXPLORING')
        self.assertEqual(mission.states[-1]['last_readiness_rejection'], '')
        self.assertFalse(mission.node.last_residual_decision.ready)  # kept, just not shown

    def test_rejection_stays_after_exploration_stops_without_handover(self):
        # After TIMEOUT, PARTIAL or FAILED the run stops, and the last rejection
        # is the reason handover never came.
        for outcome in ('TIMEOUT', 'PARTIAL', 'FAILED'):
            with self.subTest(outcome=outcome):
                mission = self.run_until_assessed({'room_1': (.4, 1.)})
                reason = mission.states[-1]['last_readiness_rejection']
                self.assertIn('room_1 destination stopping disk', reason)
                mission.node.controller.exploration_finished(outcome)
                for _ in range(3):
                    mission.step()
                self.assertNotEqual(mission.states[-1]['phase'], 'EXPLORING')
                self.assertEqual(mission.states[-1]['last_readiness_rejection'], reason)
                stopped = [d for kind, d in mission.events if kind == 'mission_state'][-1]
                self.assertEqual(stopped['last_readiness_rejection'], reason)

    def test_passed_readiness_check_reports_no_rejection(self):
        mission = self.run_until_assessed({'room_1': (.8, 1.)})
        self.assertTrue(mission.node.last_residual_decision.ready)
        self.assertEqual(mission.node.runner.outcome, 'READY_FOR_DELIVERY_WITH_RESIDUALS')
        self.assertEqual(mission.states[-1]['last_readiness_rejection'], '')

    def test_other_rejections_such_as_unsettled_localisation_are_reported(self):
        mission = self.harness(TWO_STAND_OFFS, labels={'room_1': (.8, 1.)})
        for _ in range(3):
            mission.step()
        self.assertEqual(mission.states[-1]['last_readiness_rejection'],
                         'waiting for coherent scan-time localisation')


class LoaderTests(unittest.TestCase):
    def test_ros_stand_ins_do_not_leak_into_other_tests(self):
        before = {name: sys.modules.get(name) for name in ROS_MODULES}
        load_mission_node()
        self.assertEqual({name: sys.modules.get(name) for name in ROS_MODULES}, before)
        self.assertNotIn('carehome_navigation._mission_node_without_ros', sys.modules)


if __name__ == '__main__':
    unittest.main()

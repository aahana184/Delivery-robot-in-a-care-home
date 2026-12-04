"""Keep ordinary delivery unchanged while explicitly matching experiment profiles."""
import importlib.util
from pathlib import Path
import unittest

try:
    from launch import LaunchContext as _LaunchContext
except ImportError:
    _LaunchContext = None
from carehome_task_manager.nav2_bridge import Nav2Bridge
from task_manager import FailureReason, PolicyConfig


class IntegrationProfilesTests(unittest.TestCase):
    def test_standalone_deadline_remains_300_but_scenarios_request_900(self):
        from carehome_task_manager.request_schedule import load_scenario
        self.assertEqual(PolicyConfig().request_timeout_s, 300.)
        root = Path(__file__).resolve().parents[1]
        for name in ('s1', 's3', 's4', 's5', 's6'):
            scenario = load_scenario(root / 'ros2_ws/src/carehome_task_manager/config/scenarios' / (name + '.json'))
            self.assertEqual(scenario.metadata['request_timeout_s'], 900.)

    def test_paired_typed_timeout_has_the_same_retry_reason_in_both_modes(self):
        for mode in ('fixed_order', 'adaptive'):
            with self.subTest(mode=mode):
                bridge = Nav2Bridge(None, None, policy_mode=mode, retry_patience_exceeded=True)
                self.assertEqual(bridge.classify_failure(6, 104, ''), FailureReason.NAVIGATION_TIMEOUT)
                self.assertEqual(bridge.classify_failure(6, 208, ''), FailureReason.NO_PATH)
                for status, code in ((4, 104), (5, 208), (6, 0), (6, 102), (6, 105), (6, 205), (6, 206)):
                    self.assertEqual(bridge.classify_failure(status, code, 'blocked'), FailureReason.UNKNOWN)

    def test_ordinary_adaptive_failure_classification_is_preserved(self):
        bridge = Nav2Bridge(None, None, policy_mode='adaptive')
        self.assertEqual(bridge.classify_failure(6, 104, 'controller timeout'), FailureReason.UNKNOWN)
        self.assertEqual(bridge.classify_failure(6, 208, ''), FailureReason.NO_PATH)

    @unittest.skipUnless(_LaunchContext is not None, 'requires ROS launch library')
    def test_launch_defaults_do_not_silently_extend_standalone_deadlines(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument
        root = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
        paths = {
            root / 'carehome_navigation/launch/mission.launch.py': 900.,
            root / 'carehome_navigation/launch/delivery_navigation.launch.py': 300.,
            root / 'carehome_task_manager/launch/delivery.launch.py': 300.,
        }
        for path, expected in paths.items():
            with self.subTest(path=path.name):
                spec = importlib.util.spec_from_file_location('profile_launch', path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                argument = next(a for a in module.generate_launch_description().entities
                                if isinstance(a, DeclareLaunchArgument) and a.name == 'request_timeout_s')
                context = LaunchContext()
                argument.execute(context)
                self.assertEqual(float(context.launch_configurations['request_timeout_s']), expected)

    def test_paired_cancellation_race_does_not_retry_untyped_or_safety_aborts(self):
        from task_manager import TaskManager, DeliveryRequest, NavigationOutcome
        from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts
        for mode in ('fixed_order', 'adaptive'):
            for cause in ('attempt_timeout', 'readiness_revoked'):
                for failure in (FailureReason.UNKNOWN, FailureReason.CONFIGURATION,
                                FailureReason.INVALID_GOAL, FailureReason.NO_PATH):
                    with self.subTest(mode=mode, cause=cause, failure=failure):
                        clock = ManualClock()
                        manager = TaskManager(MockNavigation(), MockPathCosts(), clock=clock,
                            run_id='paired-race', policy=PolicyConfig(mode=mode,
                                enforce_adaptive_attempt_timeout=True))
                        manager.set_readiness(True, 'grant')
                        manager.add(DeliveryRequest('r', 'room_1', 3, 0.))
                        attempt = manager.dispatch()
                        manager.on_goal_response(attempt.attempt_id, True)
                        if cause == 'attempt_timeout':
                            clock.advance(manager.policy.attempt_timeout_s)
                            manager.tick()
                        else:
                            manager.set_readiness(False)
                        self.assertEqual(manager.active, attempt)
                        manager.on_result(attempt.attempt_id, NavigationOutcome.FAILED, failure=failure)
                        expected = ('PENDING' if mode == 'fixed_order' else 'POSTPONED') if failure.retryable else 'FAILED'
                        self.assertEqual(manager.state_of('r').value, expected)
                        self.assertIsNone(manager.active)
                        self.assertEqual(manager.attempts_of('r'), 1)

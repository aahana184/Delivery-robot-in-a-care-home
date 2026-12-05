"""Exercise ROS launch argument validation without starting simulator processes."""
import importlib.util
from pathlib import Path
import unittest

try:
    from launch import LaunchContext as _LaunchContext
except ImportError:
    _LaunchContext = None


@unittest.skipUnless(_LaunchContext is not None, 'requires ROS launch library')
class MissionPolicyModesTests(unittest.TestCase):
    def policy_argument(self):
        from launch.actions import DeclareLaunchArgument
        path = Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation/launch/mission.launch.py'
        spec = importlib.util.spec_from_file_location('audited_mission_launch', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return next(action for action in module.generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument) and action.name == 'policy_mode')

    def test_implemented_policies_can_enter_the_mission_launch(self):
        from launch import LaunchContext
        from task_manager import PolicyConfig
        for mode in ('adaptive', 'baseline', 'fixed_order'):
            with self.subTest(mode=mode):
                self.assertEqual(PolicyConfig(mode=mode).mode, mode)
                context = LaunchContext()
                context.launch_configurations['policy_mode'] = mode
                try:
                    self.policy_argument().execute(context)
                except RuntimeError as exc:
                    self.fail('implemented policy refused at mission entry: ' + str(exc))

    def test_shared_attempt_limit_can_be_enabled(self):
        # Without it a fixed_order vs adaptive mission comparison runs under different
        # retry and attempt-time rules (the pair runner always enables it).
        root = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
        for launch in ('carehome_navigation/launch/mission.launch.py',
                       'carehome_task_manager/launch/delivery.launch.py'):
            text = (root / launch).read_text()
            with self.subTest(launch=launch):
                self.assertEqual(text.count('enforce_adaptive_attempt_timeout'), 3)
                self.assertIn('attempt_timeout_s', text)
        self.assertIn('"result_timeout_s", default_value="300.0"',
                      (root / 'carehome_task_manager/launch/delivery.launch.py').read_text())

    def test_invalid_policy_is_still_rejected(self):
        from launch import LaunchContext
        context = LaunchContext()
        context.launch_configurations['policy_mode'] = 'unsupported_policy'
        with self.assertRaises(RuntimeError):
            self.policy_argument().execute(context)

"""Gazebo world event commands; runs without ROS or Gazebo."""
from pathlib import Path
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager import world_events


class RemoveModelTest(unittest.TestCase):
    def test_command_targets_the_world_remove_service(self):
        command = world_events.remove_model_command('carehome', 'doorway_trolley')
        self.assertEqual(command[:4], ['gz', 'service', '-s', '/world/carehome/remove'])
        self.assertIn('gz.msgs.Entity', command)
        self.assertEqual(command[-1], 'name: "doorway_trolley" type: MODEL')

    def run_returning(self, *outputs):
        return mock.patch.object(world_events.subprocess, 'run', side_effect=[
            mock.Mock(returncode=0, stdout=out, stderr='') for out in outputs])

    def test_success_when_model_existed_and_is_gone(self):
        with self.run_returning('- doorway_trolley\n', 'data: true\n', 'No models\n'):
            self.assertTrue(world_events.remove_model('carehome', 'doorway_trolley')[0])

    def test_missing_model_is_a_failure_even_though_gazebo_says_true(self):
        with self.run_returning('- other_model\n'):
            ok, detail = world_events.remove_model('carehome', 'doorway_trolley')
        self.assertFalse(ok)
        self.assertIn('not found', detail)

    def test_model_still_present_is_a_failure(self):
        outputs = ['- doorway_trolley\n', 'data: true\n'] + \
            ['- doorway_trolley\n'] * world_events.GONE_CHECKS
        with self.run_returning(*outputs), mock.patch.object(world_events.time, 'sleep'):
            ok, detail = world_events.remove_model('carehome', 'doorway_trolley')
            self.assertFalse(ok)
            self.assertIn('still in world', detail)

    def test_missing_gz_tool_is_reported_not_raised(self):
        with mock.patch.object(world_events.subprocess, 'run', side_effect=FileNotFoundError('gz')):
            ok, detail = world_events.remove_model('carehome', 'doorway_trolley')
        self.assertFalse(ok)
        self.assertIn('gz', detail)
        

if __name__ == '__main__':
    unittest.main()

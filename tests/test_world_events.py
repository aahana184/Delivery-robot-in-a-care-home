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

    def test_success_only_when_gazebo_confirms(self):
        done = mock.Mock(returncode=0, stdout='data: true\n', stderr='')
        with mock.patch.object(world_events.subprocess, 'run', return_value=done):
            self.assertTrue(world_events.remove_model('carehome', 'doorway_trolley')[0])
        refused = mock.Mock(returncode=0, stdout='data: false\n', stderr='')
        with mock.patch.object(world_events.subprocess, 'run', return_value=refused):
            self.assertFalse(world_events.remove_model('carehome', 'doorway_trolley')[0])

    def test_missing_gz_tool_is_reported_not_raised(self):
        with mock.patch.object(world_events.subprocess, 'run', side_effect=FileNotFoundError('gz')):
            ok, detail = world_events.remove_model('carehome', 'doorway_trolley')
            self.assertFalse(ok)
            self.assertIn('gz', detail)


if __name__ == '__main__':
    unittest.main()

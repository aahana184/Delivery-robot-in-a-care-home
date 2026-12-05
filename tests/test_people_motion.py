"""S2 walking paths; runs without ROS or Gazebo."""
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager.people_motion import WALKERS, Walker, position_at
from carehome_task_manager.people_walker import main, place_people_at_start, set_pose_command

CORRIDOR_HALF_WIDTH = 1.2
PERSON_RADIUS = 0.25


class PositionTest(unittest.TestCase):
    def setUp(self):
        self.walker = Walker('p', -0.5, -5.0, 5.0, 0.4)

    def test_starts_at_y_start(self):
        self.assertEqual(position_at(self.walker, 0), (-0.5, -5.0))

    def test_reaches_the_end_then_comes_back(self):
        self.assertAlmostEqual(position_at(self.walker, 25)[1], 5.0)
        self.assertAlmostEqual(position_at(self.walker, 50)[1], -5.0)
        self.assertAlmostEqual(position_at(self.walker, 12.5)[1], 0.0)

    def test_people_stay_inside_the_corridor(self):
        for walker in WALKERS:
            for tenth in range(0, 1200):
                x, y = position_at(walker, tenth / 10)
                self.assertLessEqual(abs(x) + PERSON_RADIUS, CORRIDOR_HALF_WIDTH)
                self.assertLessEqual(abs(y), 6.0)

    def test_standing_walker_does_not_move(self):
        still = Walker('s', 0.0, 1.0, 1.0, 0.4)
        self.assertEqual(position_at(still, 30), (0.0, 1.0))


class CommandTest(unittest.TestCase):
    def test_set_pose_command(self):
        # gz rejects a second --reqtype ("At Most 1 required but received 2"),
        # so the reply type must be given with --reptype.
        self.assertEqual(set_pose_command('carehome', 'person_1', 0.5, 2.0),
                         ['gz', 'service', '-s', '/world/carehome/set_pose',
                          '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                          '--timeout', '300',
                          '--req', 'name: "person_1" position: {x: 0.500 y: 2.000 z: 0.85}'])


class StartupCheckTest(unittest.TestCase):
    def answer(self, returncode, stdout='', stderr=''):
        return subprocess.CompletedProcess([], returncode, stdout, stderr)

    def test_accepted_when_gazebo_answers_true_for_everyone(self):
        with patch('subprocess.run', return_value=self.answer(0, 'data: true\n')) as run:
            self.assertIsNone(place_people_at_start('carehome'))
        self.assertEqual(run.call_count, len(WALKERS))

    def test_gz_errors_are_reported_not_hidden(self):
        error = '--reqtype: At Most 1 required but received 2'
        with patch('subprocess.run', return_value=self.answer(114, stderr=error)):
            self.assertEqual(place_people_at_start('carehome'), error)
        with patch('subprocess.run', return_value=self.answer(0, 'data: false\n')):
            self.assertEqual(place_people_at_start('carehome'), 'data: false')

    def test_walker_exits_2_when_gazebo_never_accepts(self):
        with patch('subprocess.run', return_value=self.answer(0, 'data: false\n')), \
                patch('sys.stderr', new_callable=io.StringIO) as stderr:
            self.assertEqual(main(['--wait-s', '0']), 2)
        self.assertIn('could not move the people', stderr.getvalue())


if __name__ == '__main__':
    unittest.main()

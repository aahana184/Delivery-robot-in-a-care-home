"""S2 walking paths; runs without ROS or Gazebo."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager.people_motion import WALKERS, Walker, position_at
from carehome_task_manager.people_walker import set_pose_command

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
        command = set_pose_command('carehome', 'person_1', 0.5, 2.0)
        self.assertEqual(command[:4], ['gz', 'service', '-s', '/world/carehome/set_pose'])
        self.assertEqual(command[-1], 'name: "person_1" position: {x: 0.500 y: 2.000 z: 0.85}')


if __name__ == '__main__':
    unittest.main()

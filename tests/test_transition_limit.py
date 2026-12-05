"""survey() with almost no start-transition distance left; no ROS needed."""
from dataclasses import dataclass
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation'))
from carehome_navigation import exploration as ex


@dataclass
class Admission:  # the fields survey() reads from a CheckExplorationPath response
    valid: bool = True
    accepted: bool = True
    reason: str = ''
    stopping_allowance: float = 0.05


def room_with_a_post():
    w, h = 80, 60
    data = [0] * (w * h)
    for y in range(h):
        for x in range(w):
            if x == 0 or y in (0, h - 1) or x == w - 1:
                data[y * w + x] = 100
            elif x >= 70:
                data[y * w + x] = -1
    data[30 * w + 30] = 100          # one occupied cell, e.g. a table leg
    return ex.Grid(w, h, .05, tuple(data))


class TransitionLimitTests(unittest.TestCase):
    # A pose that is clear at clearance + tracking allowance while its cell centre is
    # not, so survey() takes the start-transition branch.
    position = (1.204, 1.352)

    def survey(self, remaining):
        grid = room_with_a_post()
        return ex.survey(grid, self.position, clearance=.22, goal_tolerance=.2, tracking_allowance=.1,
                         master=grid, start_transition_m=.5, remaining_transition_m=remaining,
                         start_admission=Admission())

    def test_only_the_stopping_allowance_left_is_a_blocked_start_not_an_error(self):
        # Used to raise ValueError('invalid start-transition distance'), which the
        # mission node turns into a permanent fault and stops the mission.
        for remaining in (0.05, 0.03):
            with self.subTest(remaining=remaining):
                result = self.survey(remaining)
                self.assertEqual(result.goals, ())
                self.assertIn('BLOCKED_START', result.blocked_start)

    def test_enough_distance_left_still_finds_goals(self):
        for remaining in (0.5, 0.1):
            with self.subTest(remaining=remaining):
                self.assertTrue(self.survey(remaining).goals)


if __name__ == '__main__':
    unittest.main()

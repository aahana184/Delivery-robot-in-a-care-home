import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/carehome_simulation"))
from carehome_simulation.checks import check_pose, scan_statistics


class SimulationMeasurementTests(unittest.TestCase):
    def test_wall_scan_accepts_finite_returns_and_out_of_range_infinity(self):
        stats = scan_statistics([2.5, 3.0, math.inf] * 120, 0.12, 3.5)
        self.assertEqual(stats["samples"], 360)
        self.assertEqual(stats["finite_returns"], 240)
        self.assertEqual(stats["minimum_m"], 2.5)

    def test_empty_flat_or_nonphysical_scan_cannot_pass(self):
        for ranges in ([], [math.inf] * 360, [0.0] * 360, [2.0] * 360):
            with self.subTest(ranges=ranges[:2]), self.assertRaises(ValueError):
                scan_statistics(ranges, 0.12, 3.5)

    def test_robot_on_floor_is_stable(self):
        check_pose(0.01, 0, 0, 0, 1)

    def test_falling_flying_or_tipped_robot_cannot_pass(self):
        for pose in ((-0.2, 0, 0, 0, 1), (2.0, 0, 0, 0, 1),
                     (0.01, 0.7, 0, 0, 0.7), (math.nan, 0, 0, 0, 1)):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                check_pose(*pose)

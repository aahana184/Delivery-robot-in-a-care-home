import math
import unittest

from shapely.geometry import box, LineString

from evaluate_trajectory import (
    localisation_error,
    orientation_error,
    obstacle_clearance,
    path_tracking_error
)


class TestTrajectoryEvaluation(unittest.TestCase):

    def test_coordinate_alignment(self):
        error = localisation_error(-3.1, -4.0, 0.0, 0.0)
        self.assertAlmostEqual(error, 0.0)

    def test_localisation_error(self):
        error = localisation_error(-2.8, -3.6, 0.0, 0.0)
        self.assertAlmostEqual(error, 0.5)

    def test_orientation_wrapping(self):
        error = orientation_error(
            math.radians(179),
            math.radians(-179)
        )
        self.assertAlmostEqual(math.degrees(error), 2.0)

    def test_obstacle_clearance(self):
        obstacles = [
            ("test_wall", box(1, -1, 2, 1))
        ]

        name, clearance = obstacle_clearance(
            0.0, 0.0, 0.0, obstacles
        )

        self.assertEqual(name, "test_wall")
        self.assertAlmostEqual(clearance, 0.962)

    def test_path_tracking_error(self):
        plans = [
            {
                "plan_id": 1,
                "time": 0.0,
                "geometry": LineString([(0, 0), (2, 0)])
            }
        ]

        error, plan_id = path_tracking_error(
            1.0, 0.3, 1.0, plans
        )

        self.assertAlmostEqual(error, 0.3)
        self.assertEqual(plan_id, 1)

    def test_replanning(self):
        plans = [
            {
                "plan_id": 1,
                "time": 0.0,
                "geometry": LineString([(0, 0), (2, 0)])
            },
            {
                "plan_id": 2,
                "time": 5.0,
                "geometry": LineString([(0, 1), (2, 1)])
            }
        ]

        error, plan_id = path_tracking_error(
            1.0, 0.8, 6.0, plans
        )

        self.assertAlmostEqual(error, 0.2)
        self.assertEqual(plan_id, 2)

    def test_no_available_plan(self):
        error, plan_id = path_tracking_error(
            1.0, 0.3, 1.0, []
        )

        self.assertIsNone(error)
        self.assertIsNone(plan_id)


if __name__ == "__main__":
    unittest.main(verbosity=2)
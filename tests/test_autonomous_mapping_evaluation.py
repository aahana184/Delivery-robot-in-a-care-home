import csv
import sys
import unittest
import importlib.util
from pathlib import Path

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("NumPy is not installed")

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(ROOT / "experiments" / "autonomous_mapping_evaluation")
)

from ground_truth_grid import classify_obstacles
from mapping_completeness import (
    evaluate_coverage,
    create_reference_grid,
    GROUND_TRUTH_FILE
)


class TestAutonomousMappingEvaluation(unittest.TestCase):

    def test_boundary_classification(self):

        geometry = [{
            "x_min": 0,
            "x_max": 0.15,
            "y_min": 0,
            "y_max": 1
        }]

        X = np.array([-0.05, 0, 0.05, 0.10, 0.15])
        Y = np.full(X.shape, 0.5)

        expected = [False, True, True, True, False]

        np.testing.assert_array_equal(
            classify_obstacles(X, Y, geometry),
            expected
        )

    def test_wall_thickness(self):

        x = -5.1 + (np.arange(204) + 0.5) * 0.05
        y = -6.15 + (np.arange(246) + 0.5) * 0.05

        with open(GROUND_TRUTH_FILE) as f:
            geometry = list(csv.DictReader(f))

        for obj in geometry:

            if obj["category"] != "wall":
                continue

            with self.subTest(wall=obj["name"]):

                if float(obj["size_x"]) <= float(obj["size_y"]):
                    X = x
                    Y = np.full(x.shape, float(obj["y"]))
                else:
                    X = np.full(y.shape, float(obj["x"]))
                    Y = y

                occupied = classify_obstacles(X, Y, [obj])

                self.assertEqual(np.count_nonzero(occupied), 3)

    def test_reference_floor_area(self):

        _, _, reference_free = create_reference_grid()

        area = np.sum(reference_free) * 0.05 ** 2

        self.assertAlmostEqual(area, 104.76, places=6)

    def test_coverage_calculation(self):

        result = {
            "run": "synthetic_test",
            "width": 3,
            "height": 1,
            "resolution": 0.05,
            "grid": np.array([[0, 100, -1]]),
            "world_from_map": [0, 0, 0],
            "origin": {
                "position": {"x": 0, "y": 0},
                "orientation": {
                    "x": 0, "y": 0, "z": 0, "w": 1
                }
            }
        }

        X = np.array([[0.025, 0.075, 0.125]])
        Y = np.full(X.shape, 0.025)

        reference_free = np.ones(X.shape, dtype=bool)

        metrics = evaluate_coverage(
            result, X, Y, reference_free
        )

        self.assertAlmostEqual(
            metrics["mapping_completeness_pct"], 200 / 3
        )

        self.assertAlmostEqual(
            metrics["correctly_free_pct"], 100 / 3
        )

        self.assertAlmostEqual(
            metrics["falsely_occupied_pct"], 100 / 3
        )


if __name__ == "__main__":
    unittest.main()
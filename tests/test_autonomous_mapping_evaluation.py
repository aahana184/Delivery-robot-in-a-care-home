import csv
import json
import sys
import tempfile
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
from custom_robot_mapping_accuracy import (
    distance_to_surface,
    summarise_errors
)
from custom_robot_occupancy_agreement import (
    agreement_metrics,
    confusion_counts
)
from custom_robot_exploration_efficiency import path_metrics
from recording_info import DEFAULT_ROBOT, resolve_robot_name
from summarise_cell_errors import errors_by_object, share_within
from summarise_custom_robot_results import exploration_statuses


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


class TestMappingAccuracy(unittest.TestCase):

    WALL = {"x_min": 0.0, "x_max": 0.2, "y_min": 0.0, "y_max": 2.0}

    def test_distance_to_surface(self):

        # (x, y, expected distance in metres)
        cases = [
            (0.0, 1.0, 0.0),      # on the wall face
            (-0.1, 1.0, 0.1),     # 10 cm outside
            (0.05, 1.0, 0.05),    # inside: distance to nearest face
            (0.1, 1.95, 0.05),    # inside, nearest face is the top
            (-0.3, -0.4, 0.5),    # diagonal from a corner (3-4-5)
            (0.1, 2.25, 0.25)     # beyond the end of the wall
        ]

        for x, y, expected in cases:

            with self.subTest(x=x, y=y):

                distance = distance_to_surface(
                    np.array([x]), np.array([y]), self.WALL
                )[0]

                self.assertAlmostEqual(distance, expected)

    def test_error_summary(self):

        metrics = summarise_errors([0, 5, 10, 15, 20])

        self.assertEqual(metrics["Occupied cells"], 5)
        self.assertAlmostEqual(metrics["Mean absolute error (cm)"], 10)
        self.assertAlmostEqual(metrics["Median error (cm)"], 10)
        self.assertAlmostEqual(metrics["RMSE (cm)"], 150 ** 0.5)
        self.assertAlmostEqual(metrics["Maximum error (cm)"], 20)
        self.assertAlmostEqual(metrics["Within 5 cm (%)"], 40)
        self.assertAlmostEqual(metrics["Within 10 cm (%)"], 60)
        self.assertAlmostEqual(metrics["Within 15 cm (%)"], 80)

    def test_rmse_is_pulled_up_by_a_few_large_errors(self):

        # Nine good cells and one bad one: the RMSE is far above
        # the typical error, which is why the README also reports
        # the error wall by wall.
        metrics = summarise_errors([1] * 9 + [30])

        self.assertAlmostEqual(metrics["Median error (cm)"], 1)
        self.assertAlmostEqual(
            metrics["RMSE (cm)"], (909 / 10) ** 0.5
        )

    def test_threshold_keeps_cells_exactly_on_the_limit(self):

        # 5 cm stored with floating-point noise still counts as
        # "within 5 cm"; 5.01 cm does not.
        metrics = summarise_errors([5.0000000001, 5.01])

        self.assertAlmostEqual(metrics["Within 5 cm (%)"], 50)

    def test_no_cells_is_an_error(self):

        with self.assertRaises(ValueError):
            summarise_errors([])

    def test_errors_by_object(self):

        rows = errors_by_object(
            ["south_wall", "north_wall", "south_wall", "north_wall"],
            [2.0, 20.0, 4.0, 28.0]
        )

        # Worst wall first
        self.assertEqual(
            [row["nearest_object"] for row in rows],
            ["north_wall", "south_wall"]
        )

        self.assertEqual(rows[0]["cells"], 2)
        self.assertAlmostEqual(rows[0]["mean_error_cm"], 24.0)
        self.assertAlmostEqual(rows[0]["max_error_cm"], 28.0)
        self.assertAlmostEqual(rows[1]["mean_error_cm"], 3.0)
        self.assertAlmostEqual(rows[1]["max_error_cm"], 4.0)

    def test_share_within_one_cell(self):

        self.assertAlmostEqual(
            share_within([0, 2.5, 5.0, 7.5], 5.0), 75
        )

    def test_committed_cell_errors_match_committed_summary(self):

        # The numbers quoted in the README must follow from the
        # committed per-cell file.
        results = (
            ROOT / "experiments" / "autonomous_mapping_evaluation"
            / "results"
        )

        with open(
            results / "custom_robot_occupied_cell_errors.csv"
        ) as f:
            cells = list(csv.DictReader(f))

        with open(results / "custom_robot_mapping_accuracy.csv") as f:
            committed = {
                row["Metric"]: float(row["Value"])
                for row in csv.DictReader(f)
            }

        metrics = summarise_errors(
            [float(cell["error_cm"]) for cell in cells]
        )

        for name, value in committed.items():

            with self.subTest(metric=name):
                self.assertAlmostEqual(
                    float(metrics[name]), value, places=4
                )

        rows = errors_by_object(
            [cell["nearest_object"] for cell in cells],
            [float(cell["error_cm"]) for cell in cells]
        )

        self.assertEqual(rows[0]["nearest_object"], "north_wall")
        self.assertEqual(rows[0]["cells"], 140)
        self.assertAlmostEqual(rows[0]["mean_error_cm"], 24.24, places=2)


class TestOccupancyAgreement(unittest.TestCase):

    def test_confusion_counts(self):

        ground_truth = np.array(
            [True, True, True, False, False, False, False, True]
        )

        slam = np.array([100, 100, 0, 100, 0, 0, -1, -1])

        TP, FP, FN, TN, unknown = confusion_counts(ground_truth, slam)

        self.assertEqual((TP, FP, FN, TN, unknown), (2, 1, 1, 2, 2))

    def test_agreement_metrics(self):

        metrics = agreement_metrics(TP=2, FP=1, FN=1, TN=6, unknown=3)

        self.assertEqual(metrics["Total evaluated cells"], 10)
        self.assertEqual(metrics["Unknown cells excluded"], 3)
        self.assertAlmostEqual(metrics["Occupied-space IoU"], 2 / 4)
        self.assertAlmostEqual(metrics["Free-space IoU"], 6 / 8)
        self.assertAlmostEqual(metrics["Mean IoU"], 0.625)
        self.assertAlmostEqual(
            metrics["Classification accuracy (%)"], 80
        )
        self.assertAlmostEqual(
            metrics["Occupied-space precision (%)"], 200 / 3
        )
        self.assertAlmostEqual(
            metrics["Occupied-space recall (%)"], 200 / 3
        )

    def test_no_occupied_cells_gives_nan_not_a_crash(self):

        metrics = agreement_metrics(TP=0, FP=0, FN=0, TN=5, unknown=0)

        self.assertTrue(np.isnan(metrics["Occupied-space IoU"]))
        self.assertAlmostEqual(
            metrics["Classification accuracy (%)"], 100
        )

    def test_shape_mismatch_is_an_error(self):

        with self.assertRaises(ValueError):
            confusion_counts(np.array([True, False]), np.array([100]))

    def test_perfect_surface_map_scores_about_half(self):

        # A 15 cm wall (x from 0 to 0.15) seen by a perfect lidar
        # from both sides. The lidar marks only the cell that holds
        # each wall face; the inside of the wall stays unknown.
        # The two faces are exactly three cells apart, so wherever
        # the grid sits, one face cell has its centre inside the
        # wall and the other has it outside. Occupied-space IoU is
        # therefore 0.5 even though the map is perfect. This is the
        # ceiling the README refers to.
        for shift in (0.005, 0.015, 0.03, 0.045):

            with self.subTest(shift=shift):

                edges = -0.25 + shift + 0.05 * np.arange(13)
                centres = (edges[:-1] + edges[1:]) / 2

                ground_truth = classify_obstacles(
                    centres,
                    np.full(centres.shape, 0.5),
                    [{
                        "x_min": 0, "x_max": 0.15,
                        "y_min": 0, "y_max": 1
                    }]
                )

                # Everything is seen as free except the two cells
                # holding a face (occupied) and the cells between
                # them (never seen, so unknown).
                left = np.searchsorted(edges, 0.0) - 1
                right = np.searchsorted(edges, 0.15) - 1

                slam = np.zeros(centres.shape, dtype=int)
                slam[left + 1:right] = -1
                slam[[left, right]] = 100

                TP, FP, FN, TN, unknown = confusion_counts(
                    ground_truth, slam
                )

                metrics = agreement_metrics(TP, FP, FN, TN, unknown)

                self.assertEqual((TP, FP, FN), (1, 1, 0))
                self.assertAlmostEqual(
                    metrics["Occupied-space IoU"], 0.5
                )


class TestExplorationEfficiency(unittest.TestCase):

    def test_distance_and_duration(self):

        # 1 m east, then 1 m north, one pose per second
        times = [0, 1, 2, 3, 4]
        positions = [(0, 0), (0.5, 0), (1, 0), (1, 0.5), (1, 1)]

        metrics = path_metrics(times, positions, 0, 4)

        self.assertAlmostEqual(metrics["Exploration duration (s)"], 4)
        self.assertAlmostEqual(
            metrics["Exploration duration (min)"], 4 / 60
        )
        self.assertAlmostEqual(
            metrics["Cumulative distance travelled (m)"], 2
        )
        self.assertAlmostEqual(
            metrics["Net displacement (m)"], 2 ** 0.5
        )
        self.assertAlmostEqual(
            metrics["Mean translational speed (m/s)"], 0.5
        )
        self.assertEqual(
            metrics["Recorded exploration pose samples"], 3
        )
        self.assertAlmostEqual(
            metrics["Maximum ground-truth sample gap (s)"], 1
        )

    def test_only_the_exploration_window_is_counted(self):

        # The robot moves 10 m in 10 s. Exploration runs from
        # 2.5 s to 7.5 s, so only 5 m and 5 s count. Both ends fall
        # between pose samples and must be interpolated.
        times = np.arange(11.0)
        positions = np.column_stack([times, np.zeros(11)])

        metrics = path_metrics(times, positions, 2.5, 7.5)

        self.assertAlmostEqual(metrics["Exploration duration (s)"], 5)
        self.assertAlmostEqual(
            metrics["Cumulative distance travelled (m)"], 5
        )
        self.assertAlmostEqual(metrics["Net displacement (m)"], 5)

    def test_unsorted_poses_are_sorted_first(self):

        metrics = path_metrics(
            [2, 0, 1], [(2, 0), (0, 0), (1, 0)], 0, 2
        )

        self.assertAlmostEqual(
            metrics["Cumulative distance travelled (m)"], 2
        )

    def test_bad_inputs_are_errors(self):

        times = [0, 1, 2]
        positions = [(0, 0), (1, 0), (2, 0)]

        with self.assertRaises(ValueError):
            path_metrics(times, positions, 2, 1)      # end before start

        with self.assertRaises(ValueError):
            path_metrics(times, positions, 0, 5)      # poses stop early

        with self.assertRaises(ValueError):
            path_metrics(
                times, [(0, 0), (float("nan"), 0), (2, 0)], 0, 2
            )


class TestExplorationGoalCount(unittest.TestCase):

    @staticmethod
    def event(time, status):
        return {"timestamp": time, "details": {"status": status}}

    def test_only_exploration_goals_are_counted(self):

        events = [
            self.event(5.0, 4),      # before exploration starts
            self.event(15.9, 4),     # exactly at the start
            self.event(100.0, 6),
            self.event(365.542, 5),  # exactly at the end
            self.event(400.0, 4)     # delivery goal, after the end
        ]

        statuses, excluded = exploration_statuses(
            events, 15.9, 365.542
        )

        self.assertEqual(statuses, [4, 6, 5])
        self.assertEqual(excluded, 2)

    def test_event_without_a_time_is_an_error(self):

        with self.assertRaises(ValueError):
            exploration_statuses(
                [{"details": {"status": 4}}], 0, 10
            )

    def test_invalid_window_is_an_error(self):

        with self.assertRaises(ValueError):
            exploration_statuses([], 10, 10)


class TestRobotName(unittest.TestCase):

    def test_name_comes_from_the_recording(self):

        with tempfile.TemporaryDirectory() as folder:

            (Path(folder) / "audit.json").write_text(
                json.dumps({"robot": "turtlebot3_burger"})
            )

            self.assertEqual(
                resolve_robot_name(folder, "some_other_robot"),
                "turtlebot3_burger"
            )

    def test_nested_name_is_accepted(self):

        with tempfile.TemporaryDirectory() as folder:

            (Path(folder) / "manifest.json").write_text(
                json.dumps({"robot": {"name": "turtlebot3_burger"}})
            )

            self.assertEqual(
                resolve_robot_name(folder), "turtlebot3_burger"
            )

    def test_argument_is_used_when_recording_is_silent(self):

        with tempfile.TemporaryDirectory() as folder:

            # A file with no robot entry, and one that is not JSON
            (Path(folder) / "audit.json").write_text(
                json.dumps({"terminal_results": []})
            )
            (Path(folder) / "manifest.json").write_text("not json")

            self.assertEqual(
                resolve_robot_name(folder, "turtlebot3_burger"),
                "turtlebot3_burger"
            )

    def test_default_keeps_the_current_name(self):

        with tempfile.TemporaryDirectory() as folder:

            self.assertEqual(resolve_robot_name(folder), DEFAULT_ROBOT)

        self.assertEqual(DEFAULT_ROBOT, "carehome_delivery_robot")


if __name__ == "__main__":
    unittest.main()
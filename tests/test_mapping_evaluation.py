"""
Tests for the older mapping evaluation in experiments/mapping_evaluation.

That folder has two self-test scripts (test_grid_utils.py and
test_mapping_accuracy.py). They are plain scripts made of asserts, so
"python3 -m unittest discover -s tests" never ran them. This file runs
them, and adds tests for the grid helpers the evaluation scripts use.

It also runs the three evaluation scripts themselves on the committed
preliminary map and checks that they still write the committed
numbers. Those tests need PyYAML, Pillow and Matplotlib and are
skipped when one of them is missing.
"""

import contextlib
import csv
import io
import os
import runpy
import subprocess
import sys
import tempfile
import unittest
import importlib.util
from pathlib import Path

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("NumPy is not installed")

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

MAPPING_DIR = ROOT / "experiments" / "mapping_evaluation"


def load_module(name, path):
    """Load one file as a module without changing sys.path."""

    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    return module


grid_utils = load_module(
    "mapping_evaluation_grid_utils", MAPPING_DIR / "grid_utils.py"
)

ground_truth_grid = load_module(
    "mapping_evaluation_ground_truth_grid",
    ROOT / "experiments" / "autonomous_mapping_evaluation"
    / "ground_truth_grid.py"
)


def run_self_test(filename):
    """Run one of the old self-test scripts; an assert in it fails."""

    # The scripts import their neighbours by plain name, so their
    # folder has to be on sys.path while they run.
    sys.path.insert(0, str(MAPPING_DIR))

    try:
        with contextlib.redirect_stdout(io.StringIO()):
            runpy.run_path(
                str(MAPPING_DIR / filename), run_name="__main__"
            )
    finally:
        sys.path.remove(str(MAPPING_DIR))


class TestOldSelfTests(unittest.TestCase):

    def test_grid_utils_self_test(self):
        run_self_test("test_grid_utils.py")

    def test_mapping_accuracy_self_test(self):
        run_self_test("test_mapping_accuracy.py")


class TestAlignedCells(unittest.TestCase):

    def test_cells_are_the_slam_maps_own_cells(self):

        # SLAM cell 0 starts at x = -0.025, so centres are at
        # 0.00, 0.05, 0.10 ... (half a cell off a grid that starts
        # at 0). Cells with centres in [0, 0.2) are cells 0 to 3.
        indices, centres = grid_utils.aligned_cells(
            0.0, 0.2, -0.025, 0.05
        )

        np.testing.assert_array_equal(indices, [0, 1, 2, 3])
        np.testing.assert_allclose(centres, [0.0, 0.05, 0.10, 0.15])

    def test_lower_bound_is_inside_and_upper_bound_is_outside(self):

        indices, centres = grid_utils.aligned_cells(
            0.05, 0.15, -0.025, 0.05
        )

        np.testing.assert_allclose(centres, [0.05, 0.10])
        np.testing.assert_array_equal(indices, [1, 2])

    def test_cells_outside_the_map_get_negative_indices(self):

        # The area starts 10 cm before the map does
        indices, centres = grid_utils.aligned_cells(
            -0.1, 0.1, 0.0, 0.05
        )

        np.testing.assert_array_equal(indices, [-2, -1, 0, 1])
        np.testing.assert_allclose(
            centres, [-0.075, -0.025, 0.025, 0.075]
        )

    def test_preliminary_map_alignment(self):

        # The committed preliminary map: origin (-1.875, -2.050)
        # plus the start offset (-3.1, -4.0). Every cell of the
        # care home appears exactly once and none is skipped.
        for slam_min, lower, upper, count in [
            (-1.875 - 3.1, -5.1, 5.1, 204),
            (-2.050 - 4.0, -6.15, 6.15, 246),
            (-1.875 - 3.1, -4.95, 4.95, 198),
            (-2.050 - 4.0, -6.0, 6.0, 240)
        ]:

            with self.subTest(slam_min=slam_min, lower=lower):

                indices, centres = grid_utils.aligned_cells(
                    lower, upper, slam_min, 0.05
                )

                self.assertEqual(len(indices), count)
                self.assertTrue(np.all(np.diff(indices) == 1))

                # Each centre really is the centre of its SLAM cell
                np.testing.assert_allclose(
                    centres,
                    slam_min + (indices + 0.5) * 0.05,
                    atol=1e-9
                )

    def test_bad_inputs_are_errors(self):

        with self.assertRaises(ValueError):
            grid_utils.aligned_cells(0, 1, 0, 0)

        with self.assertRaises(ValueError):
            grid_utils.aligned_cells(1, 1, 0, 0.05)

    def test_wall_is_three_cells_thick_on_the_slam_grid(self):

        # With inclusive edges on both sides (the old rule) a 15 cm
        # wall whose faces fall on cell centres was four cells thick.
        wall = [{"x_min": 1.2, "x_max": 1.35, "y_min": 0, "y_max": 1}]

        _, centres = grid_utils.aligned_cells(1.0, 1.6, -0.025, 0.05)

        occupied = ground_truth_grid.classify_obstacles(
            centres, np.full(centres.shape, 0.5), wall
        )

        self.assertEqual(np.count_nonzero(occupied), 3)
        np.testing.assert_allclose(
            centres[occupied], [1.20, 1.25, 1.30]
        )


class TestCorridorWidth(unittest.TestCase):

    RESOLUTION = 0.05

    def row(self, left_cell, right_cell):
        """A row of 100 cells with one wall cell on each side."""

        x = -2.475 + self.RESOLUTION * np.arange(100)

        occupied = np.zeros(100, dtype=bool)
        occupied[[left_cell, right_cell]] = True

        free = np.zeros(100, dtype=bool)
        free[left_cell + 1:right_cell] = True

        return x, occupied, free

    def test_width_is_measured_between_cell_centres(self):

        # True corridor: wall faces at -1.2 and +1.2 (2.4 m wide).
        # A perfect lidar marks the cells that contain the faces:
        # cell 25 (centre -1.225) and cell 74 (centre +1.225).
        x, occupied, free = self.row(25, 74)

        width = grid_utils.corridor_width_between_centres(
            x, occupied, free, -1.2, 1.2, 0.30
        )

        # Centre to centre is 2.45 m: within half a cell of the
        # truth on each side. The old edge-to-edge method gave
        # 2.40 m here only by luck of the grid position, and one
        # cell (5 cm) less than centre-to-centre in every case.
        self.assertAlmostEqual(width, 2.45)

    def test_no_one_cell_bias_when_faces_sit_on_cell_centres(self):

        # Shift the grid by half a cell so the wall faces sit
        # exactly on cell centres, as in the preliminary map.
        x, occupied, free = self.row(25, 73)
        x = x + 0.025

        self.assertAlmostEqual(x[25], -1.2)
        self.assertAlmostEqual(x[73], 1.2)

        width = grid_utils.corridor_width_between_centres(
            x, occupied, free, -1.2, 1.2, 0.30
        )

        # Exactly right. Measuring to the corridor-side cell edges
        # would report 2.35 m, a 5 cm underestimate.
        self.assertAlmostEqual(width, 2.40)

    def test_innermost_wall_cells_are_used(self):

        x, occupied, free = self.row(25, 74)

        # A thicker left wall: cells 23 to 26 are occupied
        occupied[23:27] = True
        free[23:27] = False

        width = grid_utils.corridor_width_between_centres(
            x, occupied, free, -1.2, 1.2, 0.30
        )

        self.assertAlmostEqual(width, x[74] - x[26])

    def test_missing_wall_cannot_be_measured(self):

        x, occupied, free = self.row(25, 74)
        occupied[74] = False

        self.assertIsNone(
            grid_utils.corridor_width_between_centres(
                x, occupied, free, -1.2, 1.2, 0.30
            )
        )

    def test_unknown_cell_in_the_corridor_cannot_be_measured(self):

        x, occupied, free = self.row(25, 74)
        free[50] = False

        self.assertIsNone(
            grid_utils.corridor_width_between_centres(
                x, occupied, free, -1.2, 1.2, 0.30
            )
        )


class TestCommittedResults(unittest.TestCase):
    """The README numbers must match the committed result files."""

    @staticmethod
    def metrics(filename):

        with open(MAPPING_DIR / "results" / filename) as file:
            return {
                row["Metric"]: float(row["Value"])
                for row in csv.DictReader(file)
            }

    def test_occupancy_counts_are_consistent(self):

        m = self.metrics("occupancy_agreement_metrics.csv")

        TP = m["True positive cells"]
        FP = m["False positive cells"]
        FN = m["False negative cells"]
        TN = m["True negative cells"]

        self.assertEqual(TP + FP + FN + TN, m["Total evaluated cells"])

        # Every cell of the 204 x 246 care-home grid is counted once
        self.assertEqual(
            m["Total evaluated cells"] + m["Unknown cells excluded"],
            204 * 246
        )

        self.assertAlmostEqual(
            m["Occupied-space IoU"], TP / (TP + FP + FN), places=4
        )
        self.assertAlmostEqual(
            m["Occupied-space recall (%)"],
            TP / (TP + FN) * 100,
            places=4
        )

    def test_corridor_width_is_within_one_cell(self):

        m = self.metrics("dimension_accuracy_metrics.csv")

        self.assertLessEqual(m["Maximum absolute error (cm)"], 5.0)
        self.assertAlmostEqual(
            m["Mean SLAM width (m)"] - m["Mean actual width (m)"],
            m["Mean signed error (cm)"] / 100,
            places=4
        )


SCRIPT_MODULES = ("yaml", "PIL", "matplotlib")

MISSING_SCRIPT_MODULES = [
    name for name in SCRIPT_MODULES
    if importlib.util.find_spec(name) is None
]


@unittest.skipIf(
    MISSING_SCRIPT_MODULES,
    "evaluation scripts need: " + ", ".join(MISSING_SCRIPT_MODULES)
)
class TestScriptsOnCommittedMap(unittest.TestCase):
    """
    Run the evaluation scripts on the committed preliminary map.

    The helper tests above cannot see a mistake made inside a script,
    for example passing shifted coordinates to a helper. These tests
    run each script from start to finish with its default map and
    offsets, and compare what it writes with the committed results.
    """

    @classmethod
    def setUpClass(cls):

        cls.temp_dir = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp_dir.cleanup)

        cls.output_dir = Path(cls.temp_dir.name).resolve()

    def run_script(self, filename):
        """Run one script and return the folder it wrote into."""

        environment = dict(os.environ)

        # Draw the figures without opening a window
        environment["MPLBACKEND"] = "Agg"

        # An absolute --output path is used as it is, so nothing is
        # written into the repository.
        result = subprocess.run(
            [
                sys.executable,
                str(MAPPING_DIR / filename),
                "--output",
                str(self.output_dir)
            ],
            capture_output=True,
            text=True,
            env=environment,
            cwd=str(self.output_dir)
        )

        self.assertEqual(
            result.returncode, 0,
            f"{filename} failed:\n{result.stderr}"
        )

        return self.output_dir

    def read_metrics(self, filename):

        with open(self.output_dir / filename) as file:
            return {
                row["Metric"]: float(row["Value"])
                for row in csv.DictReader(file)
            }

    def assert_same_as_committed(self, filename):
        """The generated CSV must hold the committed values."""

        def read_rows(path):
            with open(path, newline="") as file:
                return list(csv.reader(file))

        generated = read_rows(self.output_dir / filename)
        committed = read_rows(MAPPING_DIR / "results" / filename)

        self.assertEqual(
            len(generated), len(committed),
            f"{filename} has a different number of rows"
        )

        for new_row, old_row in zip(generated, committed):

            self.assertEqual(len(new_row), len(old_row), filename)

            for new_value, old_value in zip(new_row, old_row):

                # Numbers are compared as numbers, so a different
                # last digit on another computer is not a failure.
                try:
                    new_number = float(new_value)
                    old_number = float(old_value)
                except ValueError:
                    self.assertEqual(
                        new_value, old_value,
                        f"{filename}: {new_row} != {old_row}"
                    )
                else:
                    self.assertAlmostEqual(
                        new_number, old_number,
                        places=6,
                        msg=f"{filename}: {new_row} != {old_row}"
                    )

    def test_occupancy_agreement_script(self):

        self.run_script("occupancy_agreement.py")

        m = self.read_metrics("occupancy_agreement_metrics.csv")

        # The numbers quoted in the README
        self.assertEqual(m["True positive cells"], 396)
        self.assertEqual(m["False positive cells"], 583)
        self.assertEqual(m["False negative cells"], 9)
        self.assertEqual(m["True negative cells"], 10476)
        self.assertEqual(m["Unknown cells excluded"], 38720)
        self.assertAlmostEqual(
            m["Occupied-space recall (%)"], 97.7778, places=4
        )
        self.assertAlmostEqual(
            m["Occupied-space IoU"], 0.4008, places=4
        )

        self.assert_same_as_committed(
            "occupancy_agreement_metrics.csv"
        )

    def test_mapping_completeness_script(self):

        self.run_script("mapping_completeness.py")

        m = self.read_metrics("mapping_completeness_metrics.csv")

        self.assertAlmostEqual(
            m["Total reference floor area (m2)"], 104.76, places=4
        )
        self.assertAlmostEqual(
            m["Observed floor area (m2)"], 27.6475, places=4
        )
        self.assertAlmostEqual(
            m["Mapping completeness (%)"], 26.3913, places=4
        )

        self.assert_same_as_committed(
            "mapping_completeness_metrics.csv"
        )

    def test_dimension_accuracy_script(self):

        self.run_script("dimension_accuracy.py")

        m = self.read_metrics("dimension_accuracy_metrics.csv")

        self.assertEqual(m["Eligible measurement locations"], 26)
        self.assertEqual(m["Successful measurements"], 13)
        self.assertAlmostEqual(m["Mean SLAM width (m)"], 2.35, places=4)
        self.assertAlmostEqual(
            m["Mean signed error (cm)"], -5.0, places=4
        )

        self.assert_same_as_committed(
            "dimension_accuracy_metrics.csv"
        )
        self.assert_same_as_committed(
            "corridor_width_measurements.csv"
        )


if __name__ == "__main__":
    unittest.main()

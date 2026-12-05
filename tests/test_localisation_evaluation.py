"""Include localisation evaluation tests in repository-wide discovery."""

import importlib.util
import unittest
from pathlib import Path
import sys

MISSING = [module for module in ("numpy", "shapely")
           if importlib.util.find_spec(module) is None]

if MISSING:
    # A module-level SkipTest only becomes a skip under discovery; running
    # this file by name would show a traceback. A skipped class works both ways.
    @unittest.skip("Localisation evaluation requires NumPy and Shapely")
    class TestTrajectoryEvaluation(unittest.TestCase):
        def test_requires_numpy_and_shapely(self):
            pass
else:
    sys.path.insert(
        0,
        str(Path(__file__).resolve().parents[1]
            / "experiments/localisation_evaluation")
    )

    from test_evaluate_trajectory import (  # noqa: F401
        TestEventTimeMatching,
        TestRecorderWarnings,
        TestRobotChoice,
        TestRobotFootprintAndClearance,
        TestRobotMismatch,
        TestTrajectoryEvaluation,
        TestTrialSummary
    )

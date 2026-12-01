"""Include localisation evaluation tests in repository-wide discovery."""

import importlib.util
import unittest
from pathlib import Path
import sys

if any(
    importlib.util.find_spec(module) is None
    for module in ("numpy", "shapely")
):
    raise unittest.SkipTest(
        "Localisation evaluation requires NumPy and Shapely"
    )

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1]
        / "experiments/localisation_evaluation")
)

from test_evaluate_trajectory import TestTrajectoryEvaluation
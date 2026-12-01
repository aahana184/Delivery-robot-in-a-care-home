"""Include localisation evaluation tests in repository-wide discovery."""

from pathlib import Path
import sys

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1]
        / "experiments/localisation_evaluation")
)

from test_evaluate_trajectory import TestTrajectoryEvaluation

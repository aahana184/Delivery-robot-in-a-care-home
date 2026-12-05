"""The committed raw TurtleBot3 recordings reproduce the README's historical drift table."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "experiments/localisation_evaluation/historical_drift.py"
spec = importlib.util.spec_from_file_location("historical_drift", SCRIPT)
historical_drift = importlib.util.module_from_spec(spec)
spec.loader.exec_module(historical_drift)

# Section 13 of experiments/localisation_evaluation/README.md, and the per-trial
# mean errors in results/room_2_trial_*/summary_metrics.csv.
README_TABLE = {
    "room_2_trial_1": dict(mean_error_first_40_s_cm=1.37, first_reaches_10_cm_s=52.64,
                           final_error_cm=18.23, mean_error_cm=7.002),
    "room_2_trial_2": dict(mean_error_first_40_s_cm=0.71, first_reaches_10_cm_s=56.99,
                           final_error_cm=13.02, mean_error_cm=4.6207),
    "room_2_trial_3": dict(mean_error_first_40_s_cm=0.85, first_reaches_10_cm_s=55.37,
                           final_error_cm=17.92, mean_error_cm=6.119),
}


class HistoricalDriftTests(unittest.TestCase):
    def test_raw_recordings_reproduce_the_readme_drift_table(self):
        total = 0
        for trial, expected in README_TABLE.items():
            with self.subTest(trial=trial):
                result = historical_drift.trial_drift(historical_drift.RAW_DIR / trial)
                total += result["samples"]
                for key, value in expected.items():
                    places = 4 if key == "mean_error_cm" else 2
                    self.assertAlmostEqual(round(result[key], places), value, places=places, msg=key)
        self.assertEqual(total, 2303)  # "All 2303 samples ... were matched"

    def test_window_runs_from_active_to_the_final_status(self):
        start, end = historical_drift.evaluation_window(
            historical_drift.RAW_DIR / "room_2_trial_1/navigation_events.jsonl")
        self.assertEqual((start, end), (322.822, 401.14))


if __name__ == "__main__":
    unittest.main()

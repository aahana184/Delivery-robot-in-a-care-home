"""Recompute the historical TurtleBot3 drift table from the raw recordings.

The README's "Historical data quality and drift observations" table gives,
for each formal trial, the mean localisation error during the first 40 s,
the time the error first reached 10 cm and the final error. This script
recomputes them, and the matched-sample count, from raw_historical/.

Localisation error is the distance between the ground-truth position and the
estimated map position moved into the world frame with the fixed start
offset (OFFSET_X, OFFSET_Y in evaluate_trajectory.py). Only samples with a
matched pose are used, and only between the goal's ACTIVE status and its
final status, as in evaluate_trajectory.py.

Usage: python3 experiments/localisation_evaluation/historical_drift.py
"""
import csv
import json
import math
from pathlib import Path

RAW_DIR = Path(__file__).resolve().parent / "raw_historical"
TRIALS = ("room_2_trial_1", "room_2_trial_2", "room_2_trial_3")
# The same fixed offset as evaluate_trajectory.py: the robot starts at (-3.1, -4.0).
OFFSET_X, OFFSET_Y = -3.1, -4.0
EARLY_WINDOW_S = 40.0
DRIFT_THRESHOLD_M = 0.10
ACTIVE, FINAL = 2, (4, 5, 6)


def evaluation_window(events_file):
    """(start, end): the first ACTIVE status and the last final status, in sim seconds."""
    events = [json.loads(line) for line in events_file.read_text().splitlines() if line.strip()]
    start = min(e["received_sim_time"] for e in events if e["status"] == ACTIVE)
    end = max(e["received_sim_time"] for e in events if e["status"] in FINAL)
    return start, end


def trial_drift(trial_dir):
    """Drift figures for one trial folder holding trajectory.csv and navigation_events.jsonl."""
    start, end = evaluation_window(trial_dir / "navigation_events.jsonl")
    errors = []
    with (trial_dir / "trajectory.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time"])
            if row["tf_matched"] != "1" or not start <= t <= end:
                continue
            errors.append((t - start, math.hypot(
                float(row["actual_x"]) - float(row["estimated_x"]) - OFFSET_X,
                float(row["actual_y"]) - float(row["estimated_y"]) - OFFSET_Y)))
    early = [e for t, e in errors if t <= EARLY_WINDOW_S]
    reached = next((t for t, e in errors if e >= DRIFT_THRESHOLD_M), None)
    return {
        "samples": len(errors),
        "mean_error_cm": 100 * sum(e for _, e in errors) / len(errors),
        "mean_error_first_40_s_cm": 100 * sum(early) / len(early),
        "first_reaches_10_cm_s": reached,
        "final_error_cm": 100 * errors[-1][1],
    }


def main():
    results = {trial: trial_drift(RAW_DIR / trial) for trial in TRIALS}
    print("| Localisation measurement | Trial 1 | Trial 2 | Trial 3 |")
    print("|---|---:|---:|---:|")
    rows = (("Mean error during first 40 s (cm)", "mean_error_first_40_s_cm"),
            ("First error reaching 10 cm (s)", "first_reaches_10_cm_s"),
            ("Final localisation error (cm)", "final_error_cm"))
    for label, key in rows:
        values = " | ".join("-" if results[t][key] is None else f"{results[t][key]:.2f}" for t in TRIALS)
        print(f"| {label} | {values} |")
    print(f"Matched samples in the evaluation periods: {sum(r['samples'] for r in results.values())}")


if __name__ == "__main__":
    main()

import csv
import statistics
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

TRIALS = [
    "room_2_trial_1",
    "room_2_trial_2",
    "room_2_trial_3"
]

# Metric, statistic, display name, conversion factor
METRICS = [
    ("localisation_error_m", "mean", "Mean localisation error (cm)", 100),
    ("localisation_error_m", "rmse", "Localisation RMSE (cm)", 100),
    ("localisation_error_m", "max", "Maximum localisation error (cm)", 100),
    ("orientation_error_deg", "mean", "Mean orientation error (deg)", 1),
    ("orientation_error_deg", "rmse", "Orientation RMSE (deg)", 1),
    ("path_tracking_error_m", "mean", "Mean path-tracking error (cm)", 100),
    ("path_tracking_error_m", "rmse", "Path-tracking RMSE (cm)", 100),
    ("path_tracking_error_m", "max", "Maximum path-tracking error (cm)", 100),
    ("obstacle_clearance_m", "mean", "Mean obstacle clearance (cm)", 100),
    ("obstacle_clearance_m", "min", "Minimum obstacle clearance (cm)", 100),
    ("duration_s", "value", "Simulation duration (s)", 1),
    ("matched_pose_percentage", "value", "Pose matching (%)", 1),
    ("zero_clearance_samples", "value", "Zero-clearance samples", 1)
]


def load_trial(trial):
    file_path = RESULTS_DIR / trial / "summary_metrics.csv"

    with file_path.open() as file:
        return {
            (row["metric"], row["statistic"]): float(row["value"])
            for row in csv.DictReader(file)
            if row["value"]
        }


def main():
    trial_data = [load_trial(trial) for trial in TRIALS]

    output_dir = RESULTS_DIR / "combined"
    output_dir.mkdir(parents=True, exist_ok=True)

    output_file = output_dir / "combined_trial_metrics.csv"

    with output_file.open("w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "metric",
            "trial_1",
            "trial_2",
            "trial_3",
            "mean",
            "sample_std",
            "minimum",
            "maximum"
        ])

        for metric, statistic, label, factor in METRICS:
            values = [
                trial[(metric, statistic)] * factor
                for trial in trial_data
            ]

            mean = statistics.mean(values)
            std = statistics.stdev(values)

            writer.writerow([
                label,
                *[round(value, 4) for value in values],
                round(mean, 4),
                round(std, 4),
                round(min(values), 4),
                round(max(values), 4)
            ])

            print(f"{label}: {mean:.2f} +/- {std:.2f}")

    print(f"\nCombined results saved to: {output_file}")


if __name__ == "__main__":
    main()
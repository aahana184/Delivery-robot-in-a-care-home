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
    ("latest_path_deviation_m", "mean", "Mean latest path deviation (cm)", 100),
    ("latest_path_deviation_m", "rmse", "Latest path deviation RMSE (cm)", 100),
    ("latest_path_deviation_m", "max", "Maximum latest path deviation (cm)", 100),
    ("original_path_deviation_m", "mean", "Mean original path deviation (cm)", 100),
    ("original_path_deviation_m", "rmse", "Original path deviation RMSE (cm)", 100),
    ("original_path_deviation_m", "max", "Maximum original path deviation (cm)", 100),
    ("obstacle_clearance_m", "mean", "Mean obstacle clearance (cm)", 100),
    ("obstacle_clearance_m", "min", "Minimum obstacle clearance (cm)", 100),
    ("duration_s", "value", "Simulation duration (s)", 1),
    ("matched_pose_percentage", "value", "Pose matching (%)", 1),
    ("zero_clearance_samples", "value", "Zero-clearance samples", 1)
]


def load_trial(trial):
    file_path = RESULTS_DIR / trial / "summary_metrics.csv"

    if not file_path.exists():
        print(f"Warning: Results unavailable for {trial}")
        return {}

    with file_path.open() as file:
        return {
            (row["metric"], row["statistic"]): (
                float(row["value"])
                if row["value"].strip().lower()
                not in ("", "n/a", "none", "null")
                else None
            )
            for row in csv.DictReader(file)
        }


def main():
    trial_data = [load_trial(trial) for trial in TRIALS]

    output_dir = RESULTS_DIR / "combined"
    output_dir.mkdir(parents=True, exist_ok=True)

    output_file = output_dir / "combined_trial_metrics.csv"
    temp_file = output_dir / "combined_trial_metrics.tmp"

    with temp_file.open("w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "metric",
            "trial_1",
            "trial_2",
            "trial_3",
            "mean",
            "sample_std",
            "minimum",
            "maximum",
            "valid_trials",
            "total_trials"
        ])

        for metric, statistic, label, factor in METRICS:
            values = []

            for trial in trial_data:
                value = trial.get((metric, statistic))
                values.append(
                    value * factor if value is not None else None
                )

            valid_values = [
                value for value in values
                if value is not None
            ]

            mean = (
                statistics.mean(valid_values)
                if valid_values else None
            )

            std = (
                statistics.stdev(valid_values)
                if len(valid_values) >= 2 else None
            )

            minimum = min(valid_values) if valid_values else None
            maximum = max(valid_values) if valid_values else None

            def format_value(value):
                return round(value, 4) if value is not None else "N/A"

            writer.writerow([
                label,
                *[format_value(value) for value in values],
                format_value(mean),
                format_value(std),
                format_value(minimum),
                format_value(maximum),
                len(valid_values),
                len(TRIALS)
            ])

            print(
                f"{label}: {format_value(mean)} +/- "
                f"{format_value(std)} "
                f"({len(valid_values)}/{len(TRIALS)} valid trials)"
            )

    temp_file.replace(output_file)

    print(f"\nCombined results saved to: {output_file}")


if __name__ == "__main__":
    main()
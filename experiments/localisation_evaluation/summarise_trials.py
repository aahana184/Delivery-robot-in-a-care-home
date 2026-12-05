import csv
import statistics
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

TRIALS = [
    "delivery_room_2_trial_1",
    "delivery_room_2_trial_2",
    "delivery_room_2_trial_3"
]

# Metric, statistic, display name, conversion factor
METRICS = [
    ("localisation_error_m", "mean", "Mean localisation error (cm)", 100),
    ("localisation_error_m", "rmse", "Localisation RMSE (cm)", 100),
    ("localisation_error_m", "max", "Maximum localisation error (cm)", 100),
    ("orientation_error_deg", "mean", "Mean orientation error (deg)", 1),
    ("orientation_error_deg", "rmse", "Orientation RMSE (deg)", 1),
    ("ground_truth_path_deviation_m", "mean", "Mean ground-truth path deviation (cm)", 100),
    ("ground_truth_path_deviation_m", "rmse", "Ground-truth path deviation RMSE (cm)", 100),
    ("ground_truth_path_deviation_m", "max", "Maximum ground-truth path deviation (cm)", 100),
    ("estimated_path_deviation_m", "mean", "Mean estimated path deviation (cm)", 100),
    ("estimated_path_deviation_m", "rmse", "Estimated path deviation RMSE (cm)", 100),
    ("estimated_path_deviation_m", "max", "Maximum estimated path deviation (cm)", 100),
    ("obstacle_clearance_m", "mean", "Mean obstacle clearance (cm)", 100),
    ("obstacle_clearance_m", "min", "Minimum obstacle clearance (cm)", 100),
    ("estimated_final_goal_error_m", "value", "Estimated final goal error (cm)", 100),
    ("ground_truth_final_goal_error_m", "value", "Ground-truth final goal error (cm)", 100),
    ("within_goal_tolerance", "value", "Physical goal attainment (%)", 100),
    ("inside_room", "value", "Room entry (%)", 100),
    ("duration_s", "value", "Simulation duration (s)", 1),
    ("matched_pose_percentage", "value", "Pose matching (%)", 1),
    ("zero_clearance_samples", "value", "Zero-clearance samples", 1)
]


def load_trial(trial):
    file_path = RESULTS_DIR / trial / "summary_metrics.csv"

    if not file_path.exists():
        print(f"Warning: Results unavailable for {trial}")
        return {}

    data = {}

    with file_path.open() as file:
        for row in csv.DictReader(file):
            key = (row["metric"], row["statistic"])
            value = row["value"].strip()

            if key in (("navigation_status", "value"), ("robot", "value")):
                data[key] = value
            elif value.lower() in ("", "n/a", "none", "null"):
                data[key] = None
            else:
                data[key] = float(value)

    return data


def main():
    trial_data = [load_trial(trial) for trial in TRIALS]

    statuses = [
        trial.get(("navigation_status", "value"), "UNKNOWN")
        for trial in trial_data
    ]

    success_count = statuses.count("SUCCEEDED")

    print(f"Successful navigation trials: {success_count}/{len(TRIALS)}")

    for name, status in zip(TRIALS, statuses):
        print(f"{name}: {status}")

    output_dir = RESULTS_DIR / "delivery_combined"
    output_dir.mkdir(parents=True, exist_ok=True)

    output_file = output_dir / "combined_trial_metrics.csv"
    temp_file = output_dir / "combined_trial_metrics.tmp"

    with temp_file.open("w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "metric",
            *TRIALS,
            "mean",
            "sample_std",
            "minimum",
            "maximum",
            "valid_trials",
            "total_trials",
            "successful_outcomes"
        ])

        writer.writerow([
            "Navigation status",
            *statuses,
            "N/A", "N/A", "N/A", "N/A",
            success_count,
            len(TRIALS),
            success_count
        ])

        for metric, statistic, label, factor in METRICS:
            values = []

            for trial in trial_data:
                value = trial.get((metric, statistic))
                values.append(
                    value * factor if value is not None else None
                )

            if metric in ("within_goal_tolerance", "inside_room"):
                valid_values = [
                    value for value, status in zip(values, statuses)
                    if value in (0, 100)
                    and status in ("SUCCEEDED", "ABORTED", "CANCELED")
                ]
            else:
                valid_values = [
                    value for value, status in zip(values, statuses)
                    if value is not None and status == "SUCCEEDED"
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
                len(TRIALS),
                (
                    valid_values.count(100)
                    if metric in ("within_goal_tolerance", "inside_room")
                    else "N/A"
                )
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

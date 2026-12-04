import argparse
import csv
import json
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from evaluate_trajectory import (
    GROUND_TRUTH_FILE,
    OFFSET_X,
    OFFSET_Y
)

BASE_DIR = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", required=True)
    args = parser.parse_args()

    data_dir = BASE_DIR / "data" / args.trial
    results_dir = BASE_DIR / "results" / args.trial
    required_files = [
        results_dir / "trajectory_metrics.csv",
        results_dir / "summary_metrics.csv",
        data_dir / "planned_paths.jsonl",
        GROUND_TRUTH_FILE
    ]

    missing_files = [
        path for path in required_files if not path.is_file()
    ]

    if missing_files:
        print("Cannot regenerate figures. Missing input files:")
        for path in missing_files:
            print(path)
        print("Existing figures have been preserved.")
        return

    with (results_dir / "trajectory_metrics.csv").open() as file:
        rows = list(csv.DictReader(file))

    if not rows:
        print("No trajectory samples available. No figures generated.")
        return

    with GROUND_TRUTH_FILE.open() as file:
        obstacles = list(csv.DictReader(file))

    with (data_dir / "planned_paths.jsonl").open() as file:
        plans = [json.loads(line) for line in file]

    actual_x = [float(r["actual_x"]) for r in rows]
    actual_y = [float(r["actual_y"]) for r in rows]

    estimated_x = [
        float(r["estimated_x"]) + OFFSET_X
        if r["tf_matched"] == "1" else np.nan
        for r in rows
    ]

    estimated_y = [
        float(r["estimated_y"]) + OFFSET_Y
        if r["tf_matched"] == "1" else np.nan
        for r in rows
    ]

    # Figure 1: Trajectory comparison

    fig, ax = plt.subplots(figsize=(9, 10))

    for obstacle in obstacles:
        x = float(obstacle["x_min"])
        y = float(obstacle["y_min"])

        width = float(obstacle["x_max"]) - x
        height = float(obstacle["y_max"]) - y

        ax.add_patch(Rectangle(
            (x, y), width, height,
            facecolor="lightgrey",
            edgecolor="black",
            linewidth=0.7
        ))

    with (results_dir / "summary_metrics.csv").open() as file:
        summary = {
            row["metric"]: row["value"]
            for row in csv.DictReader(file)
            if row["statistic"] == "value"
        }

    start_time = float(summary["start_time_s"])
    end_time = float(summary["end_time_s"])

    valid_plans = sorted(
        [
            plan for plan in plans
            if plan.get("points")
            and start_time <= plan["received_sim_time"] <= end_time
        ],
        key=lambda plan: plan["received_sim_time"]
    )

    if valid_plans:
        first_plan = np.array(valid_plans[0]["points"])

        ax.plot(
            first_plan[:, 0] + OFFSET_X,
            first_plan[:, 1] + OFFSET_Y,
            "--", color="green",
            label="Initial planned path"
        )
    else:
        print("No navigation plan available. Skipping planned path.")

    ax.plot(
        actual_x, actual_y,
        color="blue", linewidth=2,
        label="Actual trajectory"
    )

    ax.plot(
        estimated_x, estimated_y,
        color="red", linestyle=":",
        linewidth=2,
        label="Estimated trajectory"
    )

    ax.scatter(
        actual_x[0], actual_y[0],
        color="black", marker="o",
        label="Start", zorder=5
    )

    ax.scatter(
        actual_x[-1], actual_y[-1],
        color="purple", marker="*",
        s=120, label="End", zorder=5
    )

    ax.set_xlim(-5.5, 5.5)
    ax.set_ylim(-6.5, 6.5)
    ax.set_aspect("equal")
    ax.set_xlabel("World X position (m)")
    ax.set_ylabel("World Y position (m)")
    ax.set_title("Robot navigation trajectory comparison")
    ax.legend(loc="upper right")
    ax.grid(alpha=0.2)

    fig.tight_layout()
    fig.savefig(
        results_dir / "trajectory_comparison.png",
        dpi=300
    )
    plt.close(fig)

    # Figure 2: Navigation performance over time

    time = [float(r["elapsed_time_s"]) for r in rows]

    ground_truth_deviation = [
        float(r["ground_truth_path_deviation_m"]) * 100
        if r["ground_truth_path_deviation_m"] else np.nan
        for r in rows
    ]

    estimated_deviation = [
        float(r["estimated_path_deviation_m"]) * 100
        if r["estimated_path_deviation_m"] else np.nan
        for r in rows
    ]

    clearance = [
        float(r["obstacle_clearance_m"]) * 100
        for r in rows
    ]

    fig, axes = plt.subplots(
        2, 1, figsize=(10, 7), sharex=True
    )

    has_ground_truth = np.any(np.isfinite(ground_truth_deviation))
    has_estimated = np.any(np.isfinite(estimated_deviation))

    if has_ground_truth or has_estimated:

        if has_ground_truth:
            axes[0].plot(
                time, ground_truth_deviation,
                color="blue",
                label="Ground-truth path deviation"
            )

        if has_estimated:
            axes[0].plot(
                time, estimated_deviation,
                color="orange",
                linestyle="--",
                label="Estimated path deviation"
            )

        axes[0].set_ylabel("Path deviation (cm)")
        axes[0].legend()
        axes[0].grid(alpha=0.3)

    else:
        axes[0].text(
            0.5, 0.5,
            "Path deviation measurements unavailable",
            ha="center", va="center",
            transform=axes[0].transAxes
        )
        axes[0].set_axis_off()

    axes[0].set_title("(A) Deviation from latest navigation plan")

    axes[1].plot(time, clearance, color="green")
    axes[1].set_ylabel("Obstacle clearance (cm)")
    axes[1].set_xlabel("Elapsed simulation time (s)")
    axes[1].set_title("(B) Obstacle clearance")
    axes[1].grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(
        results_dir / "navigation_performance.png",
        dpi=300
    )
    plt.close(fig)

    print("Both figures saved to:", results_dir)


if __name__ == "__main__":
    main()
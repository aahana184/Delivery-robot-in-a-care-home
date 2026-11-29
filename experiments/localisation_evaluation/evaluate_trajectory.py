import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from shapely.geometry import box, Point, LineString
from shapely.affinity import rotate, translate


BASE_DIR = Path(__file__).resolve().parent

GROUND_TRUTH_FILE = (
    BASE_DIR.parent
    / "mapping_evaluation"
    / "data"
    / "ground_truth_geometry.csv"
)

# Convert SLAM map coordinates into Gazebo world coordinates
OFFSET_X = -3.1
OFFSET_Y = -4.0

# Robot collision footprint in metres
ROBOT_X_MIN = -0.102
ROBOT_X_MAX = 0.038
ROBOT_Y_MIN = -0.089
ROBOT_Y_MAX = 0.089


def load_obstacles():
    obstacles = []

    with GROUND_TRUTH_FILE.open() as file:
        for row in csv.DictReader(file):
            geometry = box(
                float(row["x_min"]),
                float(row["y_min"]),
                float(row["x_max"]),
                float(row["y_max"])
            )

            obstacles.append((row["name"], geometry))

    return obstacles


def localisation_error(actual_x, actual_y,
                       estimated_x, estimated_y):

    estimated_world_x = estimated_x + OFFSET_X
    estimated_world_y = estimated_y + OFFSET_Y

    return math.hypot(
        actual_x - estimated_world_x,
        actual_y - estimated_world_y
    )


def orientation_error(actual_yaw, estimated_yaw):
    difference = actual_yaw - estimated_yaw

    return abs(math.atan2(
        math.sin(difference),
        math.cos(difference)
    ))


def obstacle_clearance(x, y, yaw, obstacles):
    footprint = box(
        ROBOT_X_MIN,
        ROBOT_Y_MIN,
        ROBOT_X_MAX,
        ROBOT_Y_MAX
    )

    footprint = rotate(
        footprint,
        yaw,
        origin=(0, 0),
        use_radians=True
    )

    footprint = translate(
        footprint,
        xoff=x,
        yoff=y
    )

    distances = [
        (name, footprint.distance(geometry))
        for name, geometry in obstacles
    ]

    return min(distances, key=lambda item: item[1])

def load_plans(plan_file):
    plans = []

    with plan_file.open() as file:
        for line in file:
            plan = json.loads(line)

            if plan["frame_id"] != "map":
                raise ValueError("Unexpected plan coordinate frame")

            points = [
                (x + OFFSET_X, y + OFFSET_Y)
                for x, y in plan["points"]
            ]

            if len(points) >= 2:
                geometry = LineString(points)
            elif len(points) == 1:
                geometry = Point(points[0])
            else:
                geometry = None

            plans.append({
                "plan_id": plan["plan_id"],
                "time": plan["received_sim_time"],
                "geometry": geometry
            })

    return sorted(plans, key=lambda plan: plan["time"])


def path_tracking_error(x, y, sim_time, plans):
    active_plan = None

    for plan in plans:
        if plan["time"] <= sim_time:
            active_plan = plan
        else:
            break

    if active_plan is None or active_plan["geometry"] is None:
        return None, None

    robot_position = Point(x, y)

    error = robot_position.distance(
        active_plan["geometry"]
    )

    return error, active_plan["plan_id"]
def original_path_deviation(x, y, sim_time, original_plan):

    if original_plan is None:
        return None

    if sim_time < original_plan["time"]:
        return None

    robot_position = Point(x, y)

    return robot_position.distance(
        original_plan["geometry"]
    )
def load_trajectory(trajectory_file):
    with trajectory_file.open() as file:
        return list(csv.DictReader(file))


def evaluate_samples(rows, plans, obstacles,
                     start_time, end_time):

    results = []

    original_plan = next(
        (
            plan for plan in plans
            if plan["geometry"] is not None
            and start_time <= plan["time"] <= end_time
        ),
        None
    )

    for row in rows:
        sim_time = float(row["sim_time"])

        if not start_time <= sim_time <= end_time:
            continue

        actual_x = float(row["actual_x"])
        actual_y = float(row["actual_y"])
        actual_yaw = float(row["actual_yaw"])

        position_error = None
        heading_error = None

        if row["tf_matched"] == "1":
            position_error = localisation_error(
                actual_x,
                actual_y,
                float(row["estimated_x"]),
                float(row["estimated_y"])
            )

            heading_error = math.degrees(
                orientation_error(
                    actual_yaw,
                    float(row["estimated_yaw"])
                )
            )

        tracking_error, plan_id = path_tracking_error(
            actual_x,
            actual_y,
            sim_time,
            plans
        )

        original_deviation = original_path_deviation(
            actual_x,
            actual_y,
            sim_time,
            original_plan
        )

        nearest_obstacle, clearance = obstacle_clearance(
            actual_x,
            actual_y,
            actual_yaw,
            obstacles
        )

        results.append({
            **row,
            "elapsed_time_s": sim_time - start_time,
            "localisation_error_m": position_error,
            "orientation_error_deg": heading_error,
            "latest_path_deviation_m": tracking_error,
            "original_path_deviation_m": original_deviation,
            "active_plan_id": plan_id,
            "obstacle_clearance_m": clearance,
            "nearest_obstacle": nearest_obstacle
        })

    return results

def calculate_statistics(results, metric):
    values = np.array([
        row[metric]
        for row in results
        if row[metric] is not None
    ], dtype=float)

    if len(values) == 0:
        return {
            "samples": 0,
            "mean": None,
            "rmse": None,
            "std": None,
            "min": None,
            "max": None
        }

    return {
        "samples": len(values),
        "mean": float(np.mean(values)),
        "rmse": float(np.sqrt(np.mean(values ** 2))),
        "std": float(np.std(values)),
        "min": float(np.min(values)),
        "max": float(np.max(values))
    }


def summarise_results(results):
    if not results:
        raise ValueError("No samples in evaluation period")

    summary = {}
    
    metrics = [
        "localisation_error_m",
        "orientation_error_deg",
        "latest_path_deviation_m",
        "original_path_deviation_m",
        "obstacle_clearance_m"
    ]

    for metric in metrics:
        summary[metric] = calculate_statistics(
            results, metric
        )

    summary["total_samples"] = len(results)

    summary["matched_pose_percentage"] = (
        100 * sum(
            row["tf_matched"] == "1"
            for row in results
        ) / len(results)
    )

    summary["zero_clearance_samples"] = sum(
        row["obstacle_clearance_m"] <= 0
        for row in results
    )

    return summary

def main():
    parser = argparse.ArgumentParser(
        description="Evaluate robot navigation performance"
    )

    parser.add_argument("--trial", required=True)
    parser.add_argument("--start-time", type=float, required=True)
    parser.add_argument("--end-time", type=float, required=True)

    args = parser.parse_args()

    if args.end_time <= args.start_time:
        raise ValueError("End time must be after start time")

    data_dir = BASE_DIR / "data" / args.trial
    results_dir = BASE_DIR / "results" / args.trial

    rows = load_trajectory(
        data_dir / "trajectory.csv"
    )

    plans = load_plans(
        data_dir / "planned_paths.jsonl"
    )

    obstacles = load_obstacles()

    results = evaluate_samples(
        rows,
        plans,
        obstacles,
        args.start_time,
        args.end_time
    )

    summary = summarise_results(results)

    summary["start_time_s"] = args.start_time
    summary["end_time_s"] = args.end_time
    summary["duration_s"] = args.end_time - args.start_time

    results_dir.mkdir(parents=True, exist_ok=True)

    with (results_dir / "trajectory_metrics.csv").open(
        "w", newline=""
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(results[0].keys())
        )

        writer.writeheader()
        writer.writerows(results)

    with (results_dir / "summary_metrics.csv").open(
        "w", newline=""
    ) as file:

        writer = csv.writer(file)
        writer.writerow(["metric", "statistic", "value"])

        for metric, statistics in summary.items():
            if isinstance(statistics, dict):
                for statistic, value in statistics.items():
                    writer.writerow([
                        metric, statistic, value
                    ])
            else:
                writer.writerow([
                    metric, "value", statistics
                ])

    print("\nEvaluation complete")
    print(json.dumps(summary, indent=4))
    print(f"\nResults saved to: {results_dir}")


if __name__ == "__main__":
    main()
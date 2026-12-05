import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from shapely.geometry import box, Point, LineString
from shapely.affinity import rotate, translate
from robot_footprint import resolve_robot, get_robot_footprint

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

# A typed start or end time may differ from the recorded event by up to
# this many seconds (people copy times by hand from the log).
EVENT_TIME_TOLERANCE_S = 0.5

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


def obstacle_clearance(x, y, yaw, obstacles, footprint=None):
    if footprint is None:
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
def load_trajectory(trajectory_file):
    with trajectory_file.open() as file:
        return list(csv.DictReader(file))


def evaluate_samples(rows, plans, obstacles,
                     start_time, end_time, footprint=None):

    results = []

    plans = [
        plan for plan in plans
        if start_time <= plan["time"] <= end_time
    ]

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

        estimated_deviation = None

        if row["tf_matched"] == "1":
            estimated_deviation, _ = path_tracking_error(
                float(row["estimated_x"]) + OFFSET_X,
                float(row["estimated_y"]) + OFFSET_Y,
                sim_time,
                plans
            )

        nearest_obstacle, clearance = obstacle_clearance(
            actual_x,
            actual_y,
            actual_yaw,
            obstacles,
            footprint
        )

        results.append({
            **row,
            "elapsed_time_s": sim_time - start_time,
            "localisation_error_m": position_error,
            "orientation_error_deg": heading_error,
            "ground_truth_path_deviation_m": tracking_error,
            "estimated_path_deviation_m": estimated_deviation,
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
        "ground_truth_path_deviation_m",
        "estimated_path_deviation_m",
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


def load_navigation_events(data_dir):
    """Read navigation_events.jsonl, or return None if the file is missing."""
    events_file = data_dir / "navigation_events.jsonl"

    if not events_file.exists():
        return None

    with events_file.open() as file:
        return [json.loads(line) for line in file if line.strip()]


def _format_times(times):
    return ", ".join(f"{t:.3f}" for t in times) if times else "none"


def find_goal(events, start_time, tolerance=EVENT_TIME_TOLERANCE_S):
    """Find the goal whose recorded start time is nearest to start_time.

    Returns (goal_id, goal_stamp). Raises ValueError if no goal starts
    within the tolerance, or if two different goals share that time.
    """
    stamps = sorted({event["goal_stamp"] for event in events})

    if not stamps:
        raise ValueError(
            "No navigation goals were recorded, so the start time "
            "cannot be matched."
        )

    nearest = min(stamps, key=lambda stamp: abs(stamp - start_time))

    if abs(nearest - start_time) > tolerance:
        close = sorted(stamps, key=lambda stamp: abs(stamp - start_time))[:3]
        raise ValueError(
            f"Start time {start_time:.3f} s does not match any recorded "
            f"goal (allowed difference {tolerance} s). "
            f"Nearest goal start times: {_format_times(sorted(close))}."
        )

    goal_ids = {
        event["goal_id"] for event in events
        if event["goal_stamp"] == nearest
    }

    if len(goal_ids) != 1:
        raise ValueError(
            f"{len(goal_ids)} different goals share the start time "
            f"{nearest:.3f} s, so the goal is ambiguous."
        )

    return next(iter(goal_ids)), nearest


def find_terminal_event(events, goal_id, end_time,
                        tolerance=EVENT_TIME_TOLERANCE_S):
    """Find the finishing status (succeeded, canceled, aborted) of a goal.

    Returns the event nearest to end_time, or None if the goal never
    finished. Raises ValueError if it finished, but not near end_time.
    """
    terminal = [
        event for event in events
        if event["goal_id"] == goal_id and event["status"] in (4, 5, 6)
    ]

    if not terminal:
        return None

    nearest = min(
        terminal,
        key=lambda event: abs(event["received_sim_time"] - end_time)
    )

    if abs(nearest["received_sim_time"] - end_time) > tolerance:
        times = sorted(event["received_sim_time"] for event in terminal)
        raise ValueError(
            f"End time {end_time:.3f} s does not match when the goal "
            f"finished (allowed difference {tolerance} s). "
            f"Recorded finish times: {_format_times(times)}."
        )

    return nearest


def snap_times_to_events(data_dir, start_time, end_time):
    """Replace typed start and end times with the recorded event times.

    If there is no events file, or the goal never finished, the typed
    times are returned unchanged. Raises ValueError for a time that is
    not close to any recorded event.
    """
    events = load_navigation_events(data_dir)

    if events is None:
        return start_time, end_time

    goal_id, goal_stamp = find_goal(events, start_time)
    terminal = find_terminal_event(events, goal_id, end_time)

    if terminal is None:
        return goal_stamp, end_time

    return goal_stamp, terminal["received_sim_time"]


def evaluate_navigation_outcome(data_dir, results,
                                start_time, end_time, room):

    outcome = {
        "navigation_status": "UNKNOWN",
        "estimated_final_goal_error_m": None,
        "ground_truth_final_goal_error_m": None,
        "within_goal_tolerance": None,
        "inside_room": None
    }

    events = load_navigation_events(data_dir)

    if events is None:
        return outcome

    goal_id, _ = find_goal(events, start_time)
    terminal = find_terminal_event(events, goal_id, end_time)

    if terminal is None:
        return outcome

    outcome["navigation_status"] = {
        4: "SUCCEEDED",
        5: "CANCELED",
        6: "ABORTED"
    }[terminal["status"]]

    if room is None:
        return outcome

    config_file = (
        BASE_DIR.parent.parent
        / "ros2_ws/src/carehome_navigation/config/room_goals.json"
    )

    with config_file.open() as file:
        config = json.load(file)

    goal = config["rooms"][room]
    bounds = config["evaluation_only_world_bounds"][room]

    goal_x = float(goal["x"])
    goal_y = float(goal["y"])

    eligible = [
        row for row in results
        if float(row["sim_time"]) <= terminal["received_sim_time"]
    ]

    if not eligible:
        return outcome

    final = max(eligible, key=lambda row: float(row["sim_time"]))

    actual_x = float(final["actual_x"])
    actual_y = float(final["actual_y"])

    actual_error = math.hypot(
        actual_x - (goal_x + OFFSET_X),
        actual_y - (goal_y + OFFSET_Y)
    )

    outcome["ground_truth_final_goal_error_m"] = actual_error
    outcome["within_goal_tolerance"] = int(actual_error <= 0.20)

    outcome["inside_room"] = int(
        bounds["x_min"] <= actual_x <= bounds["x_max"]
        and bounds["y_min"] <= actual_y <= bounds["y_max"]
    )

    if final["tf_matched"] == "1":
        outcome["estimated_final_goal_error_m"] = math.hypot(
            float(final["estimated_x"]) - goal_x,
            float(final["estimated_y"]) - goal_y
        )

    return outcome


def check_robot_matches(data_dir, robot):
    """Refuse to evaluate a recording made with a different robot."""
    metadata_file = data_dir / "metadata.json"

    if not metadata_file.exists():
        raise ValueError(
            "Recording metadata is missing. "
            "Robot identity cannot be verified."
        )

    with metadata_file.open() as file:
        metadata = json.load(file)

    if metadata.get("robot") != robot:
        raise ValueError(
            f"Robot mismatch: recording uses "
            f"{metadata.get('robot')}, "
            f"but evaluation requested {robot}."
        )


def main():
    parser = argparse.ArgumentParser(
        description="Evaluate robot navigation performance"
    )

    parser.add_argument("--trial", required=True)

    parser.add_argument(
        "--robot",
        choices=[
            "carehome_delivery_robot",
            "turtlebot3_burger"
        ],
        default=None,
        help="Robot of the recording. If not given, CAREHOME_ROBOT is "
             "used, then the default in robots.json."
    )
    parser.add_argument(
        "--room",
        choices=["room_1", "room_2", "room_3"],
        default=None
    )
    parser.add_argument("--start-time", type=float, required=True)
    parser.add_argument("--end-time", type=float, required=True)

    args = parser.parse_args()

    if args.end_time <= args.start_time:
        raise ValueError("End time must be after start time")

    robot, _ = resolve_robot(args.robot)

    data_dir = BASE_DIR / "data" / args.trial
    check_robot_matches(data_dir, robot)

    try:
        start_time, end_time = snap_times_to_events(
            data_dir, args.start_time, args.end_time
        )
    except ValueError as error:
        raise SystemExit(f"Error: {error}")

    if (start_time, end_time) != (args.start_time, args.end_time):
        print(
            f"Using recorded event times: start {start_time:.3f} s "
            f"(typed {args.start_time:.3f}), end {end_time:.3f} s "
            f"(typed {args.end_time:.3f})"
        )

    results_dir = BASE_DIR / "results" / args.trial

    rows = load_trajectory(
        data_dir / "trajectory.csv"
    )

    plans = load_plans(
        data_dir / "planned_paths.jsonl"
    )

    obstacles = load_obstacles()
    footprint = get_robot_footprint(robot)

    results = evaluate_samples(
        rows,
        plans,
        obstacles,
        start_time,
        end_time,
        footprint
    )

    summary = summarise_results(results)
    summary["robot"] = robot

    summary.update(evaluate_navigation_outcome(
        data_dir,
        results,
        start_time,
        end_time,
        args.room
    ))

    summary["start_time_s"] = start_time
    summary["end_time_s"] = end_time
    summary["duration_s"] = end_time - start_time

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
import csv
import json
from pathlib import Path

import numpy as np
import rosbag2_py

from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid

from mapping_completeness import (
    create_reference_grid,
    evaluate_coverage
)

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)


def main():

    alignment = json.loads(
        (RUN_DIR / "offline-alignment.json").read_text()
    )

    transform = np.asarray(
        alignment["world_from_map"], dtype=float
    )

    efficiency_file = (
        RESULTS_DIR
        / "custom_robot_exploration_efficiency.csv"
    )

    with open(efficiency_file) as file:
        efficiency = {
            row["Metric"]: float(row["Value"])
            for row in csv.DictReader(file)
        }

    start_time = efficiency["Exploration start (s)"]
    end_time = efficiency["Exploration end (s)"]

    X, Y, reference_free = create_reference_grid()

    reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(RUN_DIR / "bag"),
            storage_id="mcap"
        ),
        rosbag2_py.ConverterOptions("", "")
    )

    reader.set_filter(
        rosbag2_py.StorageFilter(topics=["/map"])
    )

    results = []

    while reader.has_next():

        topic, data, timestamp = reader.read_next()

        receipt_time = timestamp / 1e9

        message = deserialize_message(
            data, OccupancyGrid
        )

        stamp = message.header.stamp

        map_time = stamp.sec + stamp.nanosec / 1e9

        if receipt_time > end_time or map_time > end_time:
            continue

        if message.header.frame_id != "map":
            raise ValueError("Unexpected map frame.")

        info = message.info

        grid = np.asarray(message.data)

        if (
            info.width <= 0
            or info.height <= 0
            or info.resolution <= 0
            or grid.size != info.width * info.height
        ):
            raise ValueError("Invalid occupancy grid.")

        if not np.isin(grid, [-1, 0, 100]).all():
            raise ValueError("Unexpected occupancy values.")

        position = info.origin.position
        orientation = info.origin.orientation

        result = {
            "run": "fresh-mission-1",
            "grid": grid.reshape(info.height, info.width),
            "width": info.width,
            "height": info.height,
            "resolution": info.resolution,
            "origin": {
                "position": {
                    "x": position.x,
                    "y": position.y,
                    "z": position.z
                },
                "orientation": {
                    "x": orientation.x,
                    "y": orientation.y,
                    "z": orientation.z,
                    "w": orientation.w
                }
            },
            "world_from_map": transform
        }

        metrics = evaluate_coverage(
            result, X, Y, reference_free
        )

        results.append({
            "map_timestamp_s": map_time,
            "receipt_time_s": receipt_time,
            "exploration_elapsed_s":
                receipt_time - start_time,
            "mapping_completeness_pct":
                metrics["mapping_completeness_pct"],
            "correctly_free_pct":
                metrics["correctly_free_pct"],
            "falsely_occupied_pct":
                metrics["falsely_occupied_pct"]
        })

    # Retain the latest available map at exploration start

    initial = [
        row for row in results
        if row["receipt_time_s"] <= start_time
    ]

    during = [
        row for row in results
        if row["receipt_time_s"] > start_time
    ]

    if initial:
        baseline = initial[-1].copy()
        baseline["exploration_elapsed_s"] = 0.0
        results = [baseline] + during
    else:
        results = during

    if not results:
        raise ValueError("No exploration maps found.")

    RESULTS_DIR.mkdir(exist_ok=True)

    output = RESULTS_DIR / "custom_robot_coverage_over_time.csv"

    with open(output, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(results[0]),
            lineterminator="\n"
        )

        writer.writeheader()
        writer.writerows(results)

    print("\nCUSTOM ROBOT COVERAGE OVER TIME")
    print("-" * 50)

    print("Map observations:", len(results))

    print(
        "Initial coverage:",
        round(results[0]["mapping_completeness_pct"], 4),
        "%"
    )

    print(
        "Final coverage:",
        round(results[-1]["mapping_completeness_pct"], 4),
        "%"
    )

    print(
        "Final map timestamp:",
        results[-1]["map_timestamp_s"]
    )

    print("\nResults saved to:", output)


if __name__ == "__main__":
    main()

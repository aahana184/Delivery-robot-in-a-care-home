import csv
from pathlib import Path

import numpy as np

from load_maps import load_map
from mapping_completeness import (
    project_map,
    GROUND_TRUTH_FILE,
    REFERENCE_RESOLUTION
)
from ground_truth_grid import classify_obstacles

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)


def safe_divide(numerator, denominator):

    if denominator == 0:
        return float("nan")

    return numerator / denominator


def confusion_counts(ground_truth_occupied, slam_values):
    """
    Count how the SLAM cells agree with the ground truth.

    `slam_values` uses the ROS occupancy values: 100 occupied,
    0 free, -1 unknown. Unknown cells are counted separately and
    are not part of TP, FP, FN or TN.

    Returns (TP, FP, FN, TN, unknown).
    """

    ground_truth_occupied = np.asarray(ground_truth_occupied, dtype=bool)
    slam_values = np.asarray(slam_values)

    if ground_truth_occupied.shape != slam_values.shape:
        raise ValueError("Ground truth and SLAM cells differ in shape")

    ground_truth_free = ~ground_truth_occupied

    slam_occupied = slam_values == 100
    slam_free = slam_values == 0
    slam_unknown = slam_values == -1

    TP = int(np.sum(ground_truth_occupied & slam_occupied))
    FP = int(np.sum(ground_truth_free & slam_occupied))
    FN = int(np.sum(ground_truth_occupied & slam_free))
    TN = int(np.sum(ground_truth_free & slam_free))

    unknown = int(np.sum(slam_unknown))

    assert TP + FP + FN + TN == np.sum(~slam_unknown)

    return TP, FP, FN, TN, unknown


def agreement_metrics(TP, FP, FN, TN, unknown):
    """Turn the confusion counts into the reported agreement metrics."""

    total_known = TP + FP + FN + TN

    occupied_iou = safe_divide(
        TP, TP + FP + FN
    )

    free_iou = safe_divide(
        TN, TN + FP + FN
    )

    return {
        "True positive cells": TP,
        "False positive cells": FP,
        "False negative cells": FN,
        "True negative cells": TN,
        "Total evaluated cells": total_known,
        "Unknown cells excluded": unknown,
        "Occupied-space IoU": occupied_iou,
        "Free-space IoU": free_iou,
        "Mean IoU": (occupied_iou + free_iou) / 2,
        "Classification accuracy (%)":
            safe_divide(TP + TN, total_known) * 100,
        "Occupied-space precision (%)":
            safe_divide(TP, TP + FP) * 100,
        "Occupied-space recall (%)":
            safe_divide(TP, TP + FN) * 100
    }


def main():

    result = load_map(
        RUN_DIR,
        map_filename="extracted_exploration_map.json",
        alignment_filename="offline-alignment.json"
    )

    with open(GROUND_TRUTH_FILE) as file:
        geometry = list(csv.DictReader(file))

    # Calculate SLAM cell centres

    resolution = result["resolution"]

    x = (np.arange(result["width"]) + 0.5) * resolution
    y = (np.arange(result["height"]) + 0.5) * resolution

    X, Y = np.meshgrid(x, y)

    # Transform cell centres into the map frame

    origin = result["origin"]
    position = origin["position"]
    q = origin["orientation"]

    origin_yaw = 2 * np.arctan2(q["z"], q["w"])

    map_x = (
        np.cos(origin_yaw) * X
        - np.sin(origin_yaw) * Y
        + position["x"]
    )

    map_y = (
        np.sin(origin_yaw) * X
        + np.cos(origin_yaw) * Y
        + position["y"]
    )

    # Transform map coordinates into Gazebo world coordinates

    tx, ty, yaw = result["world_from_map"]

    world_x = np.cos(yaw) * map_x - np.sin(yaw) * map_y + tx
    world_y = np.sin(yaw) * map_x + np.cos(yaw) * map_y + ty

    # Restrict evaluation to the care-home boundaries

    inside = (
        (world_x >= -5.1)
        & (world_x < 5.1)
        & (world_y >= -6.15)
        & (world_y < 6.15)
    )

    X = world_x[inside]
    Y = world_y[inside]

    ground_truth_occupied = classify_obstacles(
        X, Y, geometry
    )

    # Use original SLAM cell values without resampling

    slam_values = result["grid"][inside]

    TP, FP, FN, TN, unknown = confusion_counts(
        ground_truth_occupied, slam_values
    )

    assert TP + FP + FN + TN + unknown == X.size

    metrics = agreement_metrics(TP, FP, FN, TN, unknown)

    RESULTS_DIR.mkdir(exist_ok=True)

    output = (
        RESULTS_DIR
        / "custom_robot_occupancy_agreement.csv"
    )

    with open(output, "w", newline="") as file:

        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["Metric", "Value"])

        for metric, value in metrics.items():
            writer.writerow([metric, round(value, 4)])

    print("\nCUSTOM ROBOT OCCUPANCY AGREEMENT")
    print("-" * 50)

    for metric, value in metrics.items():
        print(f"{metric}: {value:.4f}")

    print("\nResults saved to:", output)


if __name__ == "__main__":
    main()

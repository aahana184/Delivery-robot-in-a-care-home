import csv
from pathlib import Path

import numpy as np

from load_maps import load_map
from mapping_completeness import GROUND_TRUTH_FILE

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)


def forward_transform(x, y, tx, ty, yaw):

    world_x = tx + np.cos(yaw) * x - np.sin(yaw) * y
    world_y = ty + np.sin(yaw) * x + np.cos(yaw) * y

    return world_x, world_y


def distance_to_surface(x, y, obj):

    x_min = float(obj["x_min"])
    x_max = float(obj["x_max"])
    y_min = float(obj["y_min"])
    y_max = float(obj["y_max"])

    dx = np.maximum(
        np.maximum(x_min - x, x - x_max), 0
    )

    dy = np.maximum(
        np.maximum(y_min - y, y - y_max), 0
    )

    outside_distance = np.hypot(dx, dy)

    inside = (
        (x >= x_min)
        & (x <= x_max)
        & (y >= y_min)
        & (y <= y_max)
    )

    inside_distance = np.minimum.reduce([
        x - x_min,
        x_max - x,
        y - y_min,
        y_max - y
    ])

    return np.where(
        inside, inside_distance, outside_distance
    )


def summarise_errors(errors_cm):
    """
    Summarise the per-cell errors (in cm) into the reported metrics.

    Each error is the distance from one mapped occupied cell to the
    nearest true surface. The small tolerance keeps a cell that is
    exactly 5.0 cm away inside the "within 5 cm" group despite
    floating-point rounding.
    """

    errors_cm = np.asarray(errors_cm, dtype=float)

    if errors_cm.size == 0:
        raise ValueError("No occupied cells found")

    tolerance = 1e-6

    return {
        "Occupied cells": len(errors_cm),
        "Mean absolute error (cm)": np.mean(errors_cm),
        "Median error (cm)": np.median(errors_cm),
        "RMSE (cm)": np.sqrt(np.mean(errors_cm**2)),
        "Standard deviation (cm)": np.std(errors_cm),
        "Maximum error (cm)": np.max(errors_cm),
        "Within 5 cm (%)":
            np.mean(errors_cm <= 5 + tolerance) * 100,
        "Within 10 cm (%)":
            np.mean(errors_cm <= 10 + tolerance) * 100,
        "Within 15 cm (%)":
            np.mean(errors_cm <= 15 + tolerance) * 100
    }


def main():

    result = load_map(
        RUN_DIR,
        map_filename="extracted_exploration_map.json",
        alignment_filename="offline-alignment.json"
    )

    with open(GROUND_TRUTH_FILE) as file:
        geometry = list(csv.DictReader(file))

    rows, cols = np.where(result["grid"] == 100)

    if len(rows) == 0:
        raise ValueError("No occupied cells found")

    resolution = result["resolution"]

    x = (cols + 0.5) * resolution
    y = (rows + 0.5) * resolution

    origin = result["origin"]
    position = origin["position"]
    q = origin["orientation"]

    quaternion = np.array(
        [q["x"], q["y"], q["z"], q["w"]]
    )

    if not np.isfinite(quaternion).all():
        raise ValueError("Invalid origin quaternion")

    if not np.isclose(np.linalg.norm(quaternion), 1.0):
        raise ValueError("Non-unit origin quaternion")

    if abs(q["x"]) > 1e-6 or abs(q["y"]) > 1e-6:
        raise ValueError("Non-planar map origin")

    origin_yaw = 2 * np.arctan2(q["z"], q["w"])

    map_x, map_y = forward_transform(
        x, y,
        position["x"],
        position["y"],
        origin_yaw
    )

    world_x, world_y = forward_transform(
        map_x,
        map_y,
        *result["world_from_map"]
    )

    all_distances = np.array([
        distance_to_surface(world_x, world_y, obj)
        for obj in geometry
    ])

    nearest_indices = np.argmin(all_distances, axis=0)
    errors_cm = np.min(all_distances, axis=0) * 100

    metrics = summarise_errors(errors_cm)

    RESULTS_DIR.mkdir(exist_ok=True)

    summary_file = (
        RESULTS_DIR / "custom_robot_mapping_accuracy.csv"
    )

    with open(summary_file, "w", newline="") as file:

        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["Metric", "Value"])

        for metric, value in metrics.items():
            writer.writerow([metric, round(float(value), 4)])

    cell_file = (
        RESULTS_DIR / "custom_robot_occupied_cell_errors.csv"
    )

    with open(cell_file, "w", newline="") as file:

        writer = csv.writer(file, lineterminator="\n")

        writer.writerow([
            "x_world_m",
            "y_world_m",
            "nearest_object",
            "category",
            "error_cm"
        ])

        for i, error in enumerate(errors_cm):

            obj = geometry[nearest_indices[i]]

            writer.writerow([
                world_x[i],
                world_y[i],
                obj["name"],
                obj["category"],
                error
            ])

    print("\nCUSTOM ROBOT MAPPING ACCURACY")
    print("-" * 50)

    for metric, value in metrics.items():
        print(f"{metric}: {value:.4f}")

    print("\nSummary saved to:", summary_file)
    print("Individual errors saved to:", cell_file)


if __name__ == "__main__":
    main()

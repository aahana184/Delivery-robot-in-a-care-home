"""
Break the mapping error down by wall or object.

This script needs no raw recording. It reads the committed per-cell
file results/custom_robot_occupied_cell_errors.csv, so anyone can
rerun it from a clean checkout:

    python3 experiments/autonomous_mapping_evaluation/summarise_cell_errors.py

Each row of the input is one mapped occupied cell and its distance to
the nearest true surface. The overall RMSE hides where the error is,
so this script groups the cells by the wall or object they are
nearest to.
"""

import csv
from pathlib import Path

import numpy as np

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

CELL_FILE = RESULTS_DIR / "custom_robot_occupied_cell_errors.csv"
OUTPUT_FILE = RESULTS_DIR / "custom_robot_errors_by_object.csv"

# One map cell is 5 cm wide.
CELL_SIZE_CM = 5.0


def errors_by_object(names, errors_cm):
    """
    Group the per-cell errors by nearest object.

    Returns one dict per object with the cell count and the mean and
    maximum error in cm, sorted with the largest mean error first.
    """

    names = list(names)
    errors_cm = np.asarray(errors_cm, dtype=float)

    if len(names) != errors_cm.size:
        raise ValueError("Each error needs one object name")

    groups = {}

    for name, error in zip(names, errors_cm):
        groups.setdefault(name, []).append(error)

    rows = [
        {
            "nearest_object": name,
            "cells": len(values),
            "mean_error_cm": float(np.mean(values)),
            "max_error_cm": float(np.max(values))
        }
        for name, values in groups.items()
    ]

    return sorted(
        rows,
        key=lambda row: (-row["mean_error_cm"], row["nearest_object"])
    )


def share_within(errors_cm, limit_cm):
    """Percentage of cells whose error is at most `limit_cm`."""

    errors_cm = np.asarray(errors_cm, dtype=float)

    if errors_cm.size == 0:
        raise ValueError("No occupied cells found")

    # The tolerance keeps a cell at exactly the limit inside it.
    return float(np.mean(errors_cm <= limit_cm + 1e-6) * 100)


def main():

    with open(CELL_FILE) as file:
        cells = list(csv.DictReader(file))

    names = [cell["nearest_object"] for cell in cells]
    errors_cm = [float(cell["error_cm"]) for cell in cells]

    rows = errors_by_object(names, errors_cm)

    with open(OUTPUT_FILE, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(rows[0]),
            lineterminator="\n"
        )

        writer.writeheader()

        for row in rows:
            writer.writerow({
                key: round(value, 4)
                if isinstance(value, float) else value
                for key, value in row.items()
            })

    print("\nMAPPING ERROR BY NEAREST OBJECT")
    print("-" * 62)
    print(f"{'Object':<28}{'Cells':>8}{'Mean (cm)':>12}{'Max (cm)':>12}")

    for row in rows:
        print(
            f"{row['nearest_object']:<28}"
            f"{row['cells']:>8}"
            f"{row['mean_error_cm']:>12.2f}"
            f"{row['max_error_cm']:>12.2f}"
        )

    print(
        "\nMapped occupied cells within one cell "
        f"({CELL_SIZE_CM:.0f} cm) of a true surface: "
        f"{share_within(errors_cm, CELL_SIZE_CM):.2f}%"
    )

    print("\nResults saved to:", OUTPUT_FILE)


if __name__ == "__main__":
    main()

import argparse
import csv
from pathlib import Path

from load_maps import load_map
from recording_info import add_robot_argument, resolve_robot_name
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

    parser = argparse.ArgumentParser(
        description="Mapping completeness of the custom robot mission."
    )

    add_robot_argument(parser)

    args = parser.parse_args()

    result = load_map(
        RUN_DIR,
        map_filename="extracted_exploration_map.json",
        alignment_filename="offline-alignment.json"
    )

    X, Y, reference_free = create_reference_grid()

    metrics = evaluate_coverage(
        result, X, Y, reference_free
    )

    # The robot name comes from the recording when it is stored
    # there, otherwise from --robot.
    metrics["robot"] = resolve_robot_name(RUN_DIR, args.robot)

    RESULTS_DIR.mkdir(exist_ok=True)

    output = (
        RESULTS_DIR
        / "custom_robot_mapping_completeness.csv"
    )

    metrics = {
        key: round(float(value), 4)
        if key not in ("recording", "robot")
        else value
        for key, value in metrics.items()
    }

    with open(output, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(metrics.keys()),
            lineterminator="\n"
        )

        writer.writeheader()
        writer.writerow(metrics)

    for key, value in metrics.items():
        print(f"{key}: {value}")

    print("\nResults saved to:", output)


if __name__ == "__main__":
    main()

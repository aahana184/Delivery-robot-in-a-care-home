import argparse
import csv
import json
from pathlib import Path

from recording_info import add_robot_argument, resolve_robot_name

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)


def load_metrics(filename):

    with open(RESULTS_DIR / filename) as file:

        return {
            row["Metric"]: float(row["Value"])
            for row in csv.DictReader(file)
        }


# Keys that may hold the time (in seconds) of a navigation result.
EVENT_TIME_KEYS = ("timestamp", "receipt_time_s", "time")

# Nav2 action result codes.
STATUS_SUCCEEDED = 4
STATUS_CANCELLED = 5
STATUS_ABORTED = 6


def event_time(event):
    """Return the time of one navigation result event in seconds."""

    for key in EVENT_TIME_KEYS:

        if event.get(key) is not None:
            return float(event[key])

    raise ValueError(
        "A navigation result has no timestamp, so it cannot be "
        "placed inside or outside the exploration phase."
    )


def exploration_statuses(events, start_time, end_time):
    """
    Return the result codes of the goals that finished during
    exploration, and how many results were left out.

    The audit lists every navigation result of the whole mission,
    including the delivery that follows exploration. Only results
    with start_time <= time <= end_time belong to exploration.
    """

    if end_time <= start_time:
        raise ValueError("Invalid exploration interval.")

    statuses = []
    excluded = 0

    for event in events:

        if start_time <= event_time(event) <= end_time:
            statuses.append(event["details"]["status"])
        else:
            excluded += 1

    return statuses, excluded


def main():

    parser = argparse.ArgumentParser(
        description="Combine the custom robot evaluation results."
    )

    add_robot_argument(parser)

    args = parser.parse_args()

    with open(
        RESULTS_DIR / "custom_robot_mapping_completeness.csv"
    ) as file:
        completeness = next(csv.DictReader(file))

    accuracy = load_metrics(
        "custom_robot_mapping_accuracy.csv"
    )

    occupancy = load_metrics(
        "custom_robot_occupancy_agreement.csv"
    )

    efficiency = load_metrics(
        "custom_robot_exploration_efficiency.csv"
    )

    with open(
        RESULTS_DIR / "custom_robot_coverage_over_time.csv"
    ) as file:
        coverage = list(csv.DictReader(file))

    audit = json.loads(
        (RUN_DIR / "audit.json").read_text()
    )

    mission = json.loads(
        (RUN_DIR / "offline-mission-audit.json").read_text()
    )

    # Count only the goals that finished during exploration. The
    # window is the same one the efficiency script measured.

    statuses, excluded = exploration_statuses(
        audit["terminal_results"],
        efficiency["Exploration start (s)"],
        efficiency["Exploration end (s)"]
    )

    initial = float(
        coverage[0]["mapping_completeness_pct"]
    )

    final = float(
        coverage[-1]["mapping_completeness_pct"]
    )

    if abs(
        final - float(completeness["mapping_completeness_pct"])
    ) > 0.0001:
        raise ValueError("Final coverage results disagree.")

    rows = []

    def add(category, metric, value, unit=""):

        if isinstance(value, float):
            value = round(value, 4)

        rows.append([category, metric, value, unit])

    # Recording information

    robot = completeness.get("robot") or resolve_robot_name(
        RUN_DIR, args.robot
    )

    add("Recording", "Robot", robot)
    add("Recording", "Mission", completeness["recording"])
    add("Recording", "Number of evaluated missions", 1)

    # Mapping completeness

    for key, label, unit in [
        ("reference_floor_m2", "Reference floor area", "m2"),
        ("observed_floor_m2", "Observed floor area", "m2"),
        ("unexplored_floor_m2", "Unexplored floor area", "m2"),
        ("mapping_completeness_pct", "Mapping completeness", "%"),
        ("correctly_free_pct", "Correctly mapped free space", "%"),
        ("falsely_occupied_pct", "Falsely occupied floor space", "%")
    ]:
        add(
            "Mapping completeness",
            label,
            float(completeness[key]),
            unit
        )

    # Mapping accuracy

    for metric, value in accuracy.items():
        add("Mapping accuracy", metric, value)

    # Occupancy agreement

    for metric, value in occupancy.items():
        add("Occupancy agreement", metric, value)

    # Exploration efficiency

    for metric, value in efficiency.items():
        add("Exploration efficiency", metric, value)

    # Coverage progression

    add("Coverage progression", "Initial coverage", initial, "%")
    add("Coverage progression", "Final coverage", final, "%")

    add(
        "Coverage progression",
        "Coverage improvement",
        final - initial,
        "percentage points"
    )

    add(
        "Coverage progression",
        "Map observations",
        len(coverage)
    )

    # Exploration navigation outcomes

    add("Exploration outcome", "Navigation attempts", len(statuses))
    add(
        "Exploration outcome",
        "Succeeded",
        statuses.count(STATUS_SUCCEEDED)
    )

    add(
        "Exploration outcome",
        "Aborted",
        statuses.count(STATUS_ABORTED)
    )

    add(
        "Exploration outcome",
        "Cancelled",
        statuses.count(STATUS_CANCELLED)
    )

    add(
        "Exploration outcome",
        "Results outside exploration (not counted)",
        excluded
    )

    if statuses:
        add(
            "Exploration outcome",
            "Navigation success rate",
            statuses.count(STATUS_SUCCEEDED) / len(statuses) * 100,
            "%"
        )

    endpoint = mission["exploration_finished"][0]

    details = endpoint["details"]
    evidence = details["readiness_evidence"]

    add(
        "Exploration readiness",
        "Outcome",
        details["outcome"]
    )

    add(
        "Exploration readiness",
        "Termination reason",
        details["reason"]
    )

    add(
        "Exploration readiness",
        "Coverage complete",
        evidence["coverage_complete"]
    )

    add(
        "Exploration readiness",
        "Residual frontier cells",
        details["residual_frontier_cells"]
    )

    add(
        "Exploration readiness",
        "Residual unknown area reported by mission",
        evidence["residual_unknown_m2"],
        "m2"
    )

    add(
        "Exploration readiness",
        "Further useful exploration may remain",
        evidence["useful_exploration_may_remain"]
    )

    add(
        "Exploration readiness",
        "Required destinations",
        ", ".join(evidence["required_destinations"])
    )

    add(
        "Exploration readiness",
        "Unknown space traversable",
        evidence["unknown_space_traversable"]
    )

    output = (
        RESULTS_DIR
        / "custom_robot_combined_results.csv"
    )

    with open(output, "w", newline="") as file:

        writer = csv.writer(file, lineterminator="\n")

        writer.writerow([
            "Category",
            "Metric",
            "Value",
            "Unit"
        ])

        writer.writerows(rows)

    print("\nTotal summary metrics:", len(rows))
    print("Results saved to:", output)


if __name__ == "__main__":
    main()

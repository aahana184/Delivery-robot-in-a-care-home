import csv
import json
from pathlib import Path

import numpy as np

BASE_DIR = Path(__file__).resolve().parent
RESULTS_DIR = BASE_DIR / "results"

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)


def path_metrics(times, positions, start_time, end_time):
    """
    Work out how far and how long the robot moved while exploring.

    `times` are the ground-truth pose times in seconds and
    `positions` the matching (x, y) positions in metres. Only the
    part between `start_time` and `end_time` is counted. The position
    at each end is interpolated, so the result does not depend on
    where the nearest pose sample happens to fall.
    """

    if end_time <= start_time:
        raise ValueError("Invalid exploration interval.")

    # Sort poses by time

    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)

    order = np.argsort(times)

    times = times[order]
    positions = positions[order]

    if not np.isfinite(positions).all():
        raise ValueError("Invalid ground-truth positions.")

    if (
        len(times) < 2
        or times[0] > start_time
        or times[-1] < end_time
    ):
        raise ValueError("Incomplete trajectory coverage.")

    # Interpolate positions at exploration boundaries

    interior = (
        (times > start_time)
        & (times < end_time)
    )

    evaluation_times = np.concatenate([
        [start_time],
        times[interior],
        [end_time]
    ])

    x = np.interp(
        evaluation_times, times, positions[:, 0]
    )

    y = np.interp(
        evaluation_times, times, positions[:, 1]
    )

    # Calculate cumulative distance travelled

    steps = np.hypot(np.diff(x), np.diff(y))

    distance = float(np.sum(steps))

    displacement = float(
        np.hypot(x[-1] - x[0], y[-1] - y[0])
    )

    duration = end_time - start_time

    gaps = np.diff(times)

    relevant_gaps = gaps[
        (times[:-1] < end_time)
        & (times[1:] > start_time)
    ]

    return {
        "Exploration start (s)": start_time,
        "Exploration end (s)": end_time,
        "Exploration duration (s)": duration,
        "Exploration duration (min)": duration / 60,
        "Cumulative distance travelled (m)": distance,
        "Net displacement (m)": displacement,
        "Mean translational speed (m/s)": distance / duration,
        "Recorded exploration pose samples": int(interior.sum()),
        "Maximum ground-truth sample gap (s)":
            float(np.max(relevant_gaps))
    }


def main():

    # ROS is only needed to read the bag, so import it here. This
    # lets the unit tests import path_metrics() without ROS installed.
    import rosbag2_py

    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import String

    audit = json.loads(
        (RUN_DIR / "offline-mission-audit.json").read_text()
    )

    end_time = float(
        audit["exploration_finished"][0]["timestamp"]
    )

    reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(RUN_DIR / "bag"),
            storage_id="mcap"
        ),
        rosbag2_py.ConverterOptions("", "")
    )

    reader.set_filter(
        rosbag2_py.StorageFilter(
            topics=[
                "/mission/state",
                "/simulation/ground_truth"
            ]
        )
    )

    start_time = None
    poses = {}

    while reader.has_next():

        topic, data, timestamp = reader.read_next()

        if topic == "/mission/state":

            message = deserialize_message(data, String)
            state = json.loads(message.data)

            if (
                state["phase"] == "EXPLORING"
                and start_time is None
            ):
                start_time = timestamp / 1e9

        elif topic == "/simulation/ground_truth":

            message = deserialize_message(data, TFMessage)

            for transform in message.transforms:

                if (
                    transform.header.frame_id != "carehome"
                    or transform.child_frame_id != "carehome_robot"
                ):
                    continue

                stamp = transform.header.stamp

                time = stamp.sec + stamp.nanosec / 1e9

                position = transform.transform.translation

                poses[time] = (position.x, position.y)

    if start_time is None:
        raise ValueError("Exploration start not found.")

    times = np.array(sorted(poses))

    positions = np.array(
        [poses[t] for t in times]
    )

    metrics = path_metrics(
        times, positions, start_time, end_time
    )

    RESULTS_DIR.mkdir(exist_ok=True)

    output = (
        RESULTS_DIR
        / "custom_robot_exploration_efficiency.csv"
    )

    with open(output, "w", newline="") as file:

        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["Metric", "Value"])

        for metric, value in metrics.items():
            writer.writerow([metric, round(value, 4)])

    print("\nCUSTOM ROBOT EXPLORATION EFFICIENCY")
    print("-" * 50)

    for metric, value in metrics.items():
        print(f"{metric}: {value:.4f}")

    print("\nResults saved to:", output)


if __name__ == "__main__":
    main()

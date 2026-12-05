import argparse
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid

from recording_info import add_robot_argument, resolve_robot_name

BASE_DIR = Path(__file__).resolve().parent

RUN_DIR = (
    BASE_DIR.parent
    / "outputs"
    / "custom_robot_evaluation"
    / "fresh-mission-1"
)

parser = argparse.ArgumentParser(
    description="Extract the final exploration map from the recording."
)

add_robot_argument(parser)

args = parser.parse_args()

# The robot name comes from the recording's audit files when they
# store it, otherwise from --robot. The map this script writes is
# not consulted, so an old output cannot decide the name.
robot = resolve_robot_name(
    RUN_DIR,
    args.robot,
    files=("offline-mission-audit.json", "audit.json", "manifest.json")
)

audit = json.loads(
    (RUN_DIR / "offline-mission-audit.json").read_text()
)

endpoint = audit["exploration_finished"][0]["timestamp"]
cutoff_ns = round(endpoint * 1e9)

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

selected = None
selected_time = None
map_count = 0

while reader.has_next():
    topic, data, receipt_ns = reader.read_next()

    msg = deserialize_message(data, OccupancyGrid)
    map_count += 1

    stamp_ns = (
        msg.header.stamp.sec * 1_000_000_000
        + msg.header.stamp.nanosec
    )

    if stamp_ns <= cutoff_ns and receipt_ns <= cutoff_ns:
        if selected_time is None or receipt_ns >= selected_time:
            selected = msg
            selected_time = receipt_ns

if selected is None:
    raise RuntimeError("No eligible occupancy map found")

msg = selected
origin = msg.info.origin

result = {
    "robot": robot,
    "exploration_endpoint_s": endpoint,
    "receipt_time_s": selected_time / 1e9,
    "header": {
        "frame_id": msg.header.frame_id,
        "stamp": {
            "sec": msg.header.stamp.sec,
            "nanosec": msg.header.stamp.nanosec
        }
    },
    "info": {
        "resolution": msg.info.resolution,
        "width": msg.info.width,
        "height": msg.info.height,
        "origin": {
            "position": {
                "x": origin.position.x,
                "y": origin.position.y,
                "z": origin.position.z
            },
            "orientation": {
                "x": origin.orientation.x,
                "y": origin.orientation.y,
                "z": origin.orientation.z,
                "w": origin.orientation.w
            }
        }
    },
    "data": list(msg.data)
}

output = RUN_DIR / "extracted_exploration_map.json"
output.write_text(json.dumps(result, indent=2))

print("Map extraction complete")
print(f"Maps inspected: {map_count}")
print(f"Exploration endpoint: {endpoint:.3f} s")
print(f"Selected map receipt: {selected_time / 1e9:.3f} s")
print(f"Map dimensions: {msg.info.width} x {msg.info.height}")
print(f"Resolution: {msg.info.resolution:.4f} m")
print(f"Occupancy values: {sorted(set(msg.data))}")
print(f"Saved to: {output}")

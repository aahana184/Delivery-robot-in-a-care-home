import json
from pathlib import Path

import numpy as np


BASE_DIR = Path(__file__).resolve().parent
DATA_DIR = BASE_DIR.parent / "outputs" / "autonomous_mapping"


def load_map(
    run_dir,
    map_filename="terminal-map.json",
    alignment_filename="alignment.json"
):
    run_dir = Path(run_dir)

    with open(run_dir / map_filename) as file:
        terminal_map = json.load(file)

    with open(run_dir / alignment_filename) as file:
        alignment = json.load(file)

    info = terminal_map["info"]

    width = int(info["width"])
    height = int(info["height"])
    resolution = float(info["resolution"])

    if width <= 0 or height <= 0 or resolution <= 0:
        raise ValueError("Invalid map dimensions or resolution")

    if terminal_map["header"]["frame_id"] != "map":
        raise ValueError("Unexpected map coordinate frame")

    data = np.asarray(terminal_map["data"])

    if data.size != width * height:
        raise ValueError("Incorrect occupancy grid size")

    if not np.isin(data, [-1, 0, 100]).all():
        raise ValueError("Unexpected occupancy values")

    grid = data.reshape(height, width)

    alignment_data = alignment.get("alignment", alignment)

    transform = np.asarray(
    alignment_data["world_from_map"], dtype=float
    )

    if transform.shape != (3,) or not np.isfinite(transform).all():
        raise ValueError("Invalid alignment transform")

    return {
        "run": run_dir.name,
        "grid": grid,
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": info["origin"],
        "world_from_map": transform,
        "stamp": terminal_map["header"]["stamp"]
    }


def find_runs():
    return sorted(
        file.parent
        for file in DATA_DIR.glob("*/*/terminal-map.json")
    )


if __name__ == "__main__":

    runs = find_runs()

    if len(runs) != 4:
        raise ValueError(f"Expected four recordings, found {len(runs)}")

    for run_dir in runs:
        result = load_map(run_dir)

        print("\n" + result["run"])
        print("Dimensions:", result["grid"].shape)
        print("Resolution:", result["resolution"])
        print("Occupancy values:", np.unique(result["grid"]))
        print("Alignment:", result["world_from_map"])
        print("Map loaded successfully")

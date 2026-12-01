import json
from pathlib import Path

from shapely.geometry import Polygon, Point


CONFIG_FILE = (
    Path(__file__).resolve().parents[2]
    / "ros2_ws/src/carehome_simulation/config/robots.json"
)


def load_robot_config():
    with CONFIG_FILE.open() as file:
        return json.load(file)


def get_default_robot():
    return load_robot_config()["default_robot"]


def get_robot_footprint(robot_name):
    config = load_robot_config()

    if robot_name not in config["robots"]:
        raise ValueError(f"Unknown robot: {robot_name}")

    robot = config["robots"][robot_name]

    if "footprint_m" in robot:
        footprint = Polygon(robot["footprint_m"])

    elif "radius_m" in robot:
        footprint = Point(0, 0).buffer(
            float(robot["radius_m"])
        )

    else:
        raise ValueError(
            f"No footprint defined for {robot_name}"
        )

    if not footprint.is_valid or footprint.area <= 0:
        raise ValueError("Invalid robot footprint")

    return footprint
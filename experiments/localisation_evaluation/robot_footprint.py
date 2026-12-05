import json
import os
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


def resolve_robot(cli_robot=None):
    """Choose the robot name and say where the choice came from.

    Order: the --robot option, then the CAREHOME_ROBOT environment variable
    (the launch files follow it), then the default in robots.json.
    Returns (robot_name, source).
    """
    config = load_robot_config()
    known = sorted(config["robots"])

    if cli_robot:
        name, source = cli_robot, "--robot option"
    elif os.environ.get("CAREHOME_ROBOT"):
        name, source = os.environ["CAREHOME_ROBOT"], "CAREHOME_ROBOT"
    else:
        name, source = config["default_robot"], "robots.json default"

    if name not in config["robots"]:
        raise ValueError(
            f"Unknown robot {name!r} (from {source}). "
            f"Known robots: {known}"
        )

    return name, source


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
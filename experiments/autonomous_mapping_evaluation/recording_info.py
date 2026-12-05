"""Small helpers that read facts about a recording from its own files."""

import json
from pathlib import Path

# Used only when the recording does not say which robot it used.
DEFAULT_ROBOT = "carehome_delivery_robot"

# Files that may name the robot, checked in this order.
ROBOT_FILES = (
    "extracted_exploration_map.json",
    "offline-mission-audit.json",
    "audit.json",
    "manifest.json"
)

ROBOT_KEYS = ("robot", "robot_name", "simulated_robot")


def robot_from_data(data):
    """Return the robot name stored in one loaded JSON file, or None."""

    if not isinstance(data, dict):
        return None

    for key in ROBOT_KEYS:

        value = data.get(key)

        # Some files store {"robot": {"name": "..."}}.
        if isinstance(value, dict):
            value = value.get("name")

        if isinstance(value, str) and value.strip():
            return value.strip()

    return None


def resolve_robot_name(run_dir, fallback=None, files=ROBOT_FILES):
    """
    Find the robot name for a recording.

    The recording's own files win. If none of them names the robot,
    use `fallback` (the --robot argument), and if that is empty too,
    use DEFAULT_ROBOT.
    """

    run_dir = Path(run_dir)

    for filename in files:

        path = run_dir / filename

        if not path.is_file():
            continue

        try:
            data = json.loads(path.read_text())
        except (OSError, ValueError):
            continue

        name = robot_from_data(data)

        if name:
            return name

    return fallback or DEFAULT_ROBOT


def add_robot_argument(parser):
    """Add the shared --robot option to an argparse parser."""

    parser.add_argument(
        "--robot",
        default=None,
        help=(
            "Robot name to report when the recording's own files do "
            f"not name one (default: {DEFAULT_ROBOT})"
        )
    )

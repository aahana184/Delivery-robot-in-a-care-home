"""Pure helpers for room-goal fixtures; no ROS imports so they unit-test anywhere."""
import json
import math
from pathlib import Path


def load_fixture(path):
    data = json.loads(Path(path).read_text())
    if data.get('frame_id') != 'map':
        raise ValueError('room goals must be in the SLAM map frame')
    if not isinstance(data.get('rooms'), dict) or not data['rooms']:
        raise ValueError('fixture has no rooms')
    for room in data['rooms']:
        goal_for(data, room)
    return data


def goal_for(fixture, room):
    try:
        goal = fixture['rooms'][room]
    except KeyError:
        raise ValueError('unknown room %r; known: %s' % (room, ', '.join(sorted(fixture['rooms']))))
    values = tuple(goal.get(key) for key in ('x', 'y', 'yaw'))
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values):
        raise ValueError('room %r needs finite x, y and yaw' % room)
    return tuple(float(v) for v in values)


def yaw_to_quaternion(yaw):
    """(x, y, z, w) for a rotation about z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def inside_room(fixture, room, x, y):
    """Evaluation-only check against simulator world bounds. None if no bounds exist."""
    bounds = fixture.get('evaluation_only_world_bounds', {}).get(room)
    if bounds is None:
        return None
    return bounds['x_min'] <= x <= bounds['x_max'] and bounds['y_min'] <= y <= bounds['y_max']


def obstacle_box(fixture, name):
    """Evaluation-only obstacle footprint in simulator world coordinates."""
    try:
        box = fixture['evaluation_only_obstacles'][name]
    except KeyError:
        raise ValueError('no evaluation-only obstacle named %r' % name)
    if not box['x_min'] < box['x_max'] or not box['y_min'] < box['y_max']:
        raise ValueError('obstacle %r has an empty footprint' % name)
    return box


def clearance_to_box(box, x, y, robot_radius):
    """Gap in metres between a round robot at (x, y) and an axis-aligned box.

    Negative means the robot's footprint overlaps the box.
    """
    dx = max(box['x_min'] - x, 0.0, x - box['x_max'])
    dy = max(box['y_min'] - y, 0.0, y - box['y_max'])
    if dx == 0.0 and dy == 0.0:  # centre inside the box
        inside = min(x - box['x_min'], box['x_max'] - x, y - box['y_min'], box['y_max'] - y)
        return -inside - robot_radius
    return math.hypot(dx, dy) - robot_radius

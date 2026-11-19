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

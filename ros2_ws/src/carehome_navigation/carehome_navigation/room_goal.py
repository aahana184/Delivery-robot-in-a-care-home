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


def _point_to_segment(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _overlap_depth(a, b):
    """Separating-axis test for two convex polygons: 0 if apart, else how deep they overlap."""
    depth = math.inf
    for polygon in (a, b):
        for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
            nx, ny = y1 - y2, x2 - x1
            norm = math.hypot(nx, ny)
            if norm == 0.0:
                continue
            nx, ny = nx / norm, ny / norm
            on_a = [x * nx + y * ny for x, y in a]
            on_b = [x * nx + y * ny for x, y in b]
            overlap = min(max(on_a), max(on_b)) - max(min(on_a), min(on_b))
            if overlap <= 0.0:
                return 0.0
            depth = min(depth, overlap)
    return depth


def footprint_clearance_to_box(box, x, y, yaw, footprint):
    """Gap in metres between a polygon-shaped robot and an axis-aligned box.

    `footprint` lists the body's corners in the robot frame (x forward, y left);
    the robot stands at (x, y) facing `yaw`. Negative means the body overlaps the box.
    """
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    body = [(x + fx * cos_yaw - fy * sin_yaw, y + fx * sin_yaw + fy * cos_yaw) for fx, fy in footprint]
    obstacle = [(box['x_min'], box['y_min']), (box['x_max'], box['y_min']),
                (box['x_max'], box['y_max']), (box['x_min'], box['y_max'])]
    depth = _overlap_depth(body, obstacle)
    if depth > 0.0:
        return -depth
    gap = math.inf
    for points, polygon in ((body, obstacle), (obstacle, body)):
        for px, py in points:
            for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
                gap = min(gap, _point_to_segment(px, py, ax, ay, bx, by))
    return gap


def body_clearance_to_box(box, x, y, yaw, robot):
    """Gap between the robot described by a robots.json profile and a box."""
    if 'footprint_m' in robot:
        return footprint_clearance_to_box(box, x, y, yaw, robot['footprint_m'])
    return clearance_to_box(box, x, y, robot['radius_m'])

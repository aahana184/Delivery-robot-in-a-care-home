"""Back-and-forth walking paths for the S2 people. No ROS or Gazebo imports."""
from dataclasses import dataclass
import math

Z = 0.85                 # centre height of the 1.7 m person cylinders
PERSON_RADIUS = 0.25     # matches care_home_people.sdf
LOOK_AHEAD_M = 0.5       # a person stops this far short of the robot's edge
SIDE_MARGIN_M = 0.1


@dataclass(frozen=True)
class Walker:
    name: str
    x: float
    y_start: float
    y_end: float
    speed: float
    offset_s: float = 0.0


def _travelled(walker, t):
    length = abs(walker.y_end - walker.y_start)
    if length == 0 or walker.speed <= 0:
        return length, 0.0
    return length, ((t + walker.offset_s) * walker.speed) % (2 * length)


def position_at(walker, t):
    """(x, y) of a walker after t seconds of walking: y_start to y_end and back, forever."""
    length, distance = _travelled(walker, t)
    if distance > length:
        distance = 2 * length - distance
    direction = 1 if walker.y_end > walker.y_start else -1
    return walker.x, walker.y_start + direction * distance


def heading_at(walker, t):
    """+1 if the walker is moving towards larger y after t seconds of walking, -1 if smaller, 0 if still."""
    length, distance = _travelled(walker, t)
    if length == 0 or walker.speed <= 0:
        return 0
    outward = 1 if walker.y_end > walker.y_start else -1
    return outward if distance < length else -outward


def robot_in_the_way(walker, t, robot_xy, robot_radius):
    """True if the robot is just ahead of the walker, so the person should wait.

    People in the simulation are moved by setting their pose, so without this
    they would walk straight through the robot. Real people stop or step aside.
    """
    heading = heading_at(walker, t)
    if heading == 0 or robot_xy is None:
        return False
    x, y = position_at(walker, t)
    reach = PERSON_RADIUS + robot_radius
    ahead = (robot_xy[1] - y) * heading
    return abs(robot_xy[0] - x) < reach + SIDE_MARGIN_M and 0.0 < ahead < reach + LOOK_AHEAD_M


def centre_distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


WALKERS = (
    Walker('person_1', -0.5, -5.0, 5.0, 0.4),
    Walker('person_2', 0.5, 5.0, -5.0, 0.4, offset_s=6.0),
)

"""Back_And_forth walking paths for the S2 people. No ROS or Gazebo imports."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Walker:
    name: str
    x: float
    y_start: float
    y_end: float
    speed: float
    offset_s: float = 0.0


def position_at(walker, t):
    """(x, y) of a walker t seconds after start: y_start to y_end and back, forever."""
    length = abs(walker.y_end - walker.y_start)
    if length == 0 or walker.speed <= 0:
        return walker.x, walker.y_start
    distance = ((t + walker.offset_s) * walker.speed) % (2 * length)
    if distance > length:
        distance = 2 * length - distance
    direction = 1 if walker.y_end > walker.y_start else -1
    return walker.x, walker.y_start + direction * distance


WALKERS = (
    Walker('person_1', -0.5, -5.0, 5.0, 0.4),
    Walker('person_2', 0.5, 5.0, -5.0, 0.4, offset_s=6.0),
)


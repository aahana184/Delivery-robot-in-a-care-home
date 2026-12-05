"""Which robot is simulated, and the few facts about it that other code needs.

config/robots.json is the single list of robots. The default is the custom
delivery robot; `robot:=turtlebot3_burger` on any launch file (or the
CAREHOME_ROBOT environment variable) selects the TurtleBot3 instead.

The world files on disk include one robot model. `render_world` writes a copy of
a world with the selected robot in its place, so worlds are not duplicated per
robot. Only the model URI and the spawn height change; the instance name
`carehome_robot`, the spawn position and the ground-truth pose plugin stay.

No ROS imports at module level: unit tests load this file without ROS.
"""
import json
import math
import os
from pathlib import Path
import re
import tempfile

ROBOT_ENV = 'CAREHOME_ROBOT'
INSTANCE_NAME = 'carehome_robot'
_INCLUDE = re.compile(r'<include>(?:(?!</include>).)*?<name>\s*' + INSTANCE_NAME
                      + r'\s*</name>(?:(?!</include>).)*?</include>', re.S)


def _share(package):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def robots_file():
    source = Path(__file__).resolve().parents[1] / 'config/robots.json'
    return source if source.is_file() else _share('carehome_simulation') / 'config/robots.json'


def load_robots(path=None):
    data = json.loads(Path(path or robots_file()).read_text())
    robots = data['robots']
    for key in ('default_robot', 'mission_default_robot'):
        if data[key] not in robots:
            raise ValueError('%s %r is not a listed robot' % (key, data[key]))
    for name, robot in robots.items():
        if ('footprint_m' in robot) == ('radius_m' in robot):
            raise ValueError('%s needs exactly one of footprint_m or radius_m' % name)
        if 'footprint_m' in robot and len(robot['footprint_m']) < 3:
            raise ValueError('%s footprint needs at least three corners' % name)
        if not isinstance(robot.get('exploration_corridor_first', False), bool):
            raise ValueError('%s exploration_corridor_first must be true or false' % name)
        reach = robot.get('lidar_max_range_m')
        if reach is not None and (isinstance(reach, bool) or not isinstance(reach, (int, float))
                                  or not 0 < reach < math.inf):
            raise ValueError('%s lidar_max_range_m must be a positive number of metres' % name)
    return data


def robot_names(path=None):
    return sorted(load_robots(path)['robots'])


def default_robot(path=None):
    """CAREHOME_ROBOT if set, otherwise the default in robots.json."""
    data = load_robots(path)
    name = os.environ.get(ROBOT_ENV) or data['default_robot']
    if name not in data['robots']:
        raise ValueError('%s=%r is not one of %s' % (ROBOT_ENV, name, sorted(data['robots'])))
    return name


def mission_default_robot(path=None):
    """Robot the exploration mission and its labelling tool use unless told otherwise.

    This is the custom delivery robot, like default_robot. It is a separate key
    because exploration's safety disc is set per robot (exploration_clearance_m),
    and the mission does not follow CAREHOME_ROBOT: pass robot:= to use another one,
    for example turtlebot3_burger.
    """
    return load_robots(path)['mission_default_robot']


def robot_profile(name=None, path=None):
    data = load_robots(path)
    name = name or default_robot(path)
    try:
        return dict(data['robots'][name], name=name)
    except KeyError:
        raise ValueError('unknown robot %r; choose one of %s' % (name, sorted(data['robots'])))


def circumscribed_radius(profile):
    """Radius of the circle the robot sweeps when it turns on the spot."""
    if 'radius_m' in profile:
        return float(profile['radius_m'])
    return max(math.hypot(x, y) for x, y in profile['footprint_m'])


def inscribed_radius(profile):
    """Largest circle about the turning centre that fits inside the footprint."""
    if 'radius_m' in profile:
        return float(profile['radius_m'])
    corners = profile['footprint_m']
    best = math.inf
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        length = math.hypot(bx - ax, by - ay)
        best = min(best, abs(ax * by - bx * ay) / length)
    return best


def front_extent(profile):
    """How far the body reaches ahead of base_footprint."""
    if 'front_extent_m' in profile:
        return float(profile['front_extent_m'])
    if 'radius_m' in profile:
        return float(profile['radius_m'])
    return max(x for x, _ in profile['footprint_m'])


def reach_from_lidar(profile):
    """Farthest point of the body from the LiDAR, in the horizontal plane."""
    lx, ly = profile['lidar_offset_m'][:2]
    if 'radius_m' in profile:
        return math.hypot(lx, ly) + float(profile['radius_m'])
    return max(math.hypot(x - lx, y - ly) for x, y in profile['footprint_m'])


def lidar_origin(profile, x, y, heading):
    """World position of the LiDAR for a robot standing at (x, y) facing `heading`."""
    lx, ly = profile['lidar_offset_m'][:2]
    return (x + lx * math.cos(heading) - ly * math.sin(heading),
            y + lx * math.sin(heading) + ly * math.cos(heading))


def motion_interlocks(profile):
    """Smallest LiDAR range (driving ahead, turning) the mapping check allows.

    Measured from the LiDAR: 0.48 m beyond the front of the body when driving and
    0.208 m beyond its farthest corner when turning, which is 0.55 m and 0.35 m
    for the TurtleBot3 Burger.
    """
    return (front_extent(profile) - profile['lidar_offset_m'][0] + 0.48,
            reach_from_lidar(profile) + 0.208)


def contact_window(profile, surface_x):
    """Where base_footprint may be when the body rests against a surface at `surface_x`."""
    front = surface_x - front_extent(profile)
    return front - 0.10, front + 0.05


def urdf_path(profile):
    return _share(profile['urdf_package']) / profile['urdf']


def model_path(profile):
    """Directory to add to GZ_SIM_RESOURCE_PATH so model://<gazebo_model> resolves."""
    return _share(profile['model_package']) / 'models'


def world_text_for(text, profile):
    """World SDF text with `profile`'s robot in place of the one written in the file."""
    match = _INCLUDE.search(text)
    if match is None:
        raise ValueError('world has no <include> named %r to place the robot in' % INSTANCE_NAME)
    block = match.group(0)
    block, uris = re.subn(r'<uri>[^<]*</uri>', '<uri>model://%s</uri>' % profile['gazebo_model'],
                          block, count=1)

    def lift(pose):
        values = pose.group(1).split()
        if len(values) != 6:
            raise ValueError('robot include pose must have six values, got %r' % pose.group(1))
        values[2] = '%g' % profile['spawn_z_m']
        return '<pose>%s</pose>' % ' '.join(values)

    block, poses = re.subn(r'<pose>([^<]*)</pose>', lift, block, count=1)
    if uris != 1 or poses != 1:
        raise ValueError('robot include needs one <uri> and one <pose>')
    return text[:match.start()] + block + text[match.end():]


def render_world(world_file, profile, out_dir=None):
    """Write the world with the selected robot and return the new file's path.

    Each call gets its own folder unless `out_dir` is given: simulations run side
    by side on separate domains, and fixture worlds reuse the names of real ones.
    """
    world_file = Path(world_file)
    if out_dir is None:
        out_dir = tempfile.mkdtemp(prefix='carehome_world.')
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rendered = out_dir / ('%s__%s.sdf' % (world_file.stem, profile['name']))
    rendered.write_text(world_text_for(world_file.read_text(), profile))
    return rendered

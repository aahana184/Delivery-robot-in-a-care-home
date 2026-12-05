"""SLAM Toolbox parameters for the selected robot.

config/slam.yaml holds the settings every robot shares. A robot whose sensor
differs has config/slam_robots/<robot>.yaml with only the values that change
(the custom robot's 8 m lidar range). `slam_params_for` merges the two into one
file and returns its path, so the SLAM launch and the mission read the same
numbers.

Same approach as carehome_navigation/robot_params.py, repeated here because
this package must not depend on carehome_navigation.
"""
from pathlib import Path
import tempfile

import yaml


def merged(base, overrides):
    """Deep merge: values in `overrides` win, everything else comes from `base`."""
    if overrides is None:        # a section whose lines are all commented out
        return base
    if not isinstance(base, dict) or not isinstance(overrides, dict):
        return overrides
    result = dict(base)
    for key, value in overrides.items():
        result[key] = merged(base[key], value) if key in base else value
    return result


def overrides_file(config_dir, robot):
    return Path(config_dir) / 'slam_robots' / (robot + '.yaml')


def slam_params_text(config_dir, robot):
    base = yaml.safe_load((Path(config_dir) / 'slam.yaml').read_text())
    extra = overrides_file(config_dir, robot)
    if extra.is_file():
        base = merged(base, yaml.safe_load(extra.read_text()) or {})
    header = '# Generated for robot %r from slam.yaml%s. Do not edit.\n' % (
        robot, ' + slam_robots/%s.yaml' % robot if extra.is_file() else '')
    return header + yaml.safe_dump(base, sort_keys=False)


def slam_parameters(config_dir, robot):
    """The slam_toolbox node's parameters for `robot`, as a dictionary."""
    return yaml.safe_load(slam_params_text(config_dir, robot))['slam_toolbox']['ros__parameters']


def slam_params_for(config_dir, robot, out_dir=None):
    """SLAM parameter file for `robot`: the shared file itself, or a merged copy."""
    if not overrides_file(config_dir, robot).is_file():
        return Path(config_dir) / 'slam.yaml'
    if out_dir is None:          # one folder per launch: launches run side by side
        out_dir = tempfile.mkdtemp(prefix='carehome_slam.')
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / ('slam__%s.yaml' % robot)
    path.write_text(slam_params_text(config_dir, robot))
    return path

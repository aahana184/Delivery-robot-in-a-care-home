"""Nav2 parameters for the selected robot.

config/nav2_params.yaml holds the settings every robot shares. A robot that
needs different values has config/robots/<robot>.yaml with only those values.
`nav2_params_for` merges the two into one file and returns its path, so every
Nav2 node, the bringup helper and the launch files read the same numbers.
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
    return Path(config_dir) / 'robots' / (robot + '.yaml')


def nav2_params_text(config_dir, robot):
    base = yaml.safe_load((Path(config_dir) / 'nav2_params.yaml').read_text())
    extra = overrides_file(config_dir, robot)
    if extra.is_file():
        base = merged(base, yaml.safe_load(extra.read_text()) or {})
    header = '# Generated for robot %r from nav2_params.yaml%s. Do not edit.\n' % (
        robot, ' + robots/%s.yaml' % robot if extra.is_file() else '')
    return header + yaml.safe_dump(base, sort_keys=False)


def nav2_params_for(config_dir, robot, out_dir=None):
    """Nav2 parameter file for `robot`: the shared file itself, or a merged copy."""
    if not overrides_file(config_dir, robot).is_file():
        return Path(config_dir) / 'nav2_params.yaml'
    if out_dir is None:          # one folder per launch: launches run side by side
        out_dir = tempfile.mkdtemp(prefix='carehome_nav2.')
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / ('nav2_params__%s.yaml' % robot)
    path.write_text(nav2_params_text(config_dir, robot))
    return path

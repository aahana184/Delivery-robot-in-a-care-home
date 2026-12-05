"""Persist operator-selected room poses in the current sensor-built map."""
import json
import math
import os
from pathlib import Path
import tempfile


def save_label(filename, map_session_id, grid, label, pose, clearance=0.22):
    if (not map_session_id or not label.strip() or len(pose) != 3
            or not all(math.isfinite(v) for v in pose) or not grid.clear(*pose[:2], clearance)):
        raise ValueError('label requires a finite pose with footprint clearance in known free space')
    path = Path(filename)
    data = {}
    if path.is_file():
        data = json.loads(path.read_text())
    if data.get('map_session_id') != map_session_id:
        data = {'map_session_id': map_session_id, 'frame_id': 'map', 'test_fixture': False,
                'provenance': 'Operator-labelled RViz 2D Goal Pose in the current live SLAM map',
                'destinations': {}}
    if data.get('test_fixture') is not False or data.get('frame_id') != 'map':
        raise ValueError('refusing to relabel a test fixture or non-map coordinate file')
    data['destinations'][label] = dict(zip(('x', 'y', 'yaw'), pose))
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
            temporary = stream.name
            json.dump(data, stream, indent=2, allow_nan=False)
            stream.write('\n')
        os.replace(temporary, path)
    finally:
        if temporary is not None and os.path.exists(temporary):
            os.unlink(temporary)


def readiness_margin_problem(grid, pose, clearance, stop_tolerance):
    """Why the mission's readiness check would reject this label in the current map, or None.

    Readiness needs clearance + Nav2's stop tolerance clear around each label (in both
    the SLAM map and the costmap), but save_label only checks the clearance. A label
    in that gap is saved yet never becomes ready, so the label tool warns about it.
    """
    needed = clearance + stop_tolerance
    if grid.clear(*pose[:2], needed):
        return None
    return ('readiness needs %.2f m clear around a label (clearance %.2f m + Nav2 stop tolerance '
            '%.2f m) and the current map does not show that yet. If the spot is near a wall or '
            'furniture the mission will never be ready; pick a spot further away.'
            % (needed, clearance, stop_tolerance))

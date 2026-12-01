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

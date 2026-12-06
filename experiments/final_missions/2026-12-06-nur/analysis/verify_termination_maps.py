#!/usr/bin/env python3
"""Select failed-trial maps using the recorded source STOPPED event clock."""
import json
from pathlib import Path
import shutil
import sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
from audit_bag import reader,stamp,export_map

for name in sys.argv[1:]:
    run=Path('/evidence')/name
    a=json.loads((run/'offline-mission-audit.json').read_text())
    events=[json.loads(s) for s in (run/'mission-events.jsonl').read_text().splitlines()]
    stop=next(x for x in events if x['event_type']=='mission_state' and x['details'].get('phase')=='STOPPED')
    cutoff=stop['timestamp']+a['mission_clock_origin_sim_s']
    r=reader(run/'bag');r.set_filter(rosbag2_py.StorageFilter(topics=['/map']))
    cls=get_message('nav_msgs/msg/OccupancyGrid');selected=None
    while r.has_next():
        _,data,ns=r.read_next();m=deserialize_message(data,cls)
        if ns/1e9<=cutoff and stamp(m.header.stamp)<=cutoff:selected=(m,ns)
    if selected is None:raise RuntimeError('No eligible termination map for '+name)
    history=run/'map-derivation-history';history.mkdir(exist_ok=True)
    for ext in ['json','pgm','yaml']:
        old=run/('termination-map-verified.'+ext)
        if old.exists() and not (history/old.name).exists():shutil.copyfile(old,history/old.name)
    export_map(run,'termination-map-verified',selected[0],selected[1],cutoff)
    (history/'README.txt').write_text('These earlier derived maps used the subscriber receipt clock. The canonical termination-map-verified files now use the recorded source STOPPED event clock. Raw bag and original live observer snapshots are unchanged.\n')
    print(name,'source_stop_sim_s',cutoff,'map_receipt_sim_s',selected[1]/1e9)

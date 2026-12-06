#!/usr/bin/env python3
"""Cross-check adapter results against recorded Nav2 status UUIDs and enrich status inventory."""
from collections import Counter
import json
from pathlib import Path
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

run=Path('/evidence')/sys.argv[1]
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(run/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/delivery/status','/navigate_to_pose/_action/status']))
status_type=get_message('carehome_interfaces/msg/DeliveryStatus');nav_type=get_message('action_msgs/msg/GoalStatusArray')
last={};nav={}
while r.has_next():
    topic,data,ns=r.read_next()
    if topic=='/delivery/status':
        m=deserialize_message(data,status_type);v=message_to_ordereddict(m);v['receipt_sim_absolute_s']=ns/1e9;last[m.request_id]=v
    else:
        m=deserialize_message(data,nav_type)
        for s in m.status_list:
            if s.status in (4,5,6):nav[tuple(s.goal_info.goal_id.uuid)]=s.status
checks=[];sequences={}
for name in ['mission','delivery']:
    events=[json.loads(s) for s in (run/(name+'-events.jsonl')).read_text().splitlines()]
    accepted={x['attempt_id']:tuple(x['details']['goal_uuid']) for x in events if x['event_type']=='nav2_goal_accepted'}
    for x in events:
        if x['event_type']!='nav2_result':continue
        goal=accepted.get(x['attempt_id']);observed=nav.get(goal)
        checks.append({'source':name,'attempt_id':x['attempt_id'],'adapter_status':x['details']['status'],
                       'recorded_action_status':observed,'matches':observed==x['details']['status']})
    sequences[name]={}
    for source in sorted({x['source'] for x in events}):
        seq=sorted({x['sequence'] for x in events if x['source']==source})
        sequences[name][source]={'first':seq[0] if seq else None,'last':seq[-1] if seq else None,
            'unique_count':len(seq),'missing_in_observed_range':(seq[-1]-seq[0]+1-len(seq)) if seq else 0}
result={'matched_results':sum(x['matches'] for x in checks),'total_adapter_results':len(checks),
        'mismatches':[x for x in checks if not x['matches']],'event_sequence_inventory':sequences,
        'latest_delivery_statuses':last,'checks':checks}
(run/'result-status-crosscheck.json').write_text(json.dumps(result,indent=2)+'\n')
a=json.loads((run/'offline-mission-audit.json').read_text());a['latest_delivery_statuses']=last
(run/'offline-mission-audit.json').write_text(json.dumps(a,indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k not in ('checks','latest_delivery_statuses')},indent=2))
if result['mismatches']:sys.exit(2)

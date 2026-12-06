#!/usr/bin/env python3
"""Audit stopped official bags, retaining raw clock origins and sampled arrivals."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
import rosbag2_py
from tf2_ros import Buffer

ROOT=Path('/workspaces/Robot-carehome')

def stamp(t):return t.sec+t.nanosec/1e9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def save(p,data):p.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
def reader(path):
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    return r

def export_map(run,name,msg,receipt,cutoff):
    data=message_to_ordereddict(msg);data['data']=list(msg.data)
    data.update(robot='carehome_delivery_robot',receipt_sim_absolute_s=receipt/1e9,
                cutoff_sim_absolute_s=cutoff,selection_rule='Latest bag receipt and map header no later than cutoff')
    save(run/(name+'.json'),data)
    pixels=bytes(205 if v<0 else 0 if v>=65 else 254 if v<=25 else 205
        for y in range(msg.info.height-1,-1,-1)
        for v in msg.data[y*msg.info.width:(y+1)*msg.info.width])
    (run/(name+'.pgm')).write_bytes(f'P5\n{msg.info.width} {msg.info.height}\n255\n'.encode()+pixels)
    p=msg.info.origin.position
    (run/(name+'.yaml')).write_text(f'image: {name}.pgm\nmode: trinary\nresolution: {msg.info.resolution}\n'
        f'origin: [{p.x}, {p.y}, {yaw(msg.info.origin.orientation)}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')

def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);args=parser.parse_args();run=args.run
    if not (run/'bag/metadata.yaml').exists():raise RuntimeError('Recorder has not finalised metadata')
    rclpy.init();bag=reader(run/'bag')
    types={t.name:t.type for t in bag.get_all_topics_and_types()}
    selected={'/mission/events','/mission/state','/delivery/events','/delivery/status','/delivery/ownership',
              '/delivery/requests','/simulation/ground_truth','/tf','/tf_static','/odom','/scan'}
    classes={t:get_message(v) for t,v in types.items() if t in selected}
    counts=Counter();ranges={};events={'mission':[],'delivery':[]};states=[];statuses=[];requests=[]
    owners=[];truth=[];odometry=[];scans=[];seen=set();tf=Buffer(cache_time=Duration(seconds=10000))
    while bag.has_next():
        topic,data,ns=bag.read_next();counts[topic]+=1
        if topic not in ranges:ranges[topic]=[ns,ns]
        ranges[topic][1]=ns
        if topic not in classes:continue
        m=deserialize_message(data,classes[topic])
        if topic in ('/mission/events','/delivery/events'):
            key=(topic,m.run_id,m.source,m.sequence)
            if key in seen:continue
            seen.add(key)
            e=message_to_ordereddict(m);e['receipt_sim_absolute_s']=ns/1e9
            e['details']=json.loads(m.details_json or '{}')
            events['mission' if topic=='/mission/events' else 'delivery'].append(e)
        elif topic=='/mission/state':
            state=json.loads(m.data);state['receipt_sim_absolute_s']=ns/1e9
            if not states or state.get('phase')!=states[-1].get('phase'):states.append(state)
        elif topic=='/delivery/status':
            s=message_to_ordereddict(m);s['receipt_sim_absolute_s']=ns/1e9
            statuses.append(s)
        elif topic=='/delivery/requests':requests.append(message_to_ordereddict(m))
        elif topic=='/delivery/ownership':
            o=message_to_ordereddict(m);o['clock_origin_sim_absolute_s']=stamp(m.clock_origin)
            if not owners or (o['ready'],o['ownership_id'])!=(owners[-1]['ready'],owners[-1]['ownership_id']):owners.append(o)
        elif topic=='/simulation/ground_truth':
            for t in m.transforms:
                if t.child_frame_id=='carehome_robot':
                    p=t.transform.translation
                    truth.append({'stamp':stamp(t.header.stamp),'receipt':ns/1e9,
                                  'x':p.x,'y':p.y,'yaw':yaw(t.transform.rotation)})
        elif topic in ('/tf','/tf_static'):
            for t in m.transforms:
                if topic=='/tf_static':tf.set_transform_static(t,'recorded')
                elif stamp(t.header.stamp)<=120:tf.set_transform(t,'recorded')
        elif topic=='/odom' and stamp(m.header.stamp)<=120:
            v=m.twist.twist
            odometry.append((stamp(m.header.stamp),math.hypot(v.linear.x,v.linear.y),abs(v.angular.z)))
        elif topic=='/scan' and not scans:
            scans.append({'range_max':float(m.range_max),'range_min':float(m.range_min),'beams':len(m.ranges),'frame':m.header.frame_id})
    del bag
    mission_origin=next((s['clock_origin'] for s in states if 'clock_origin' in s),None)
    delivery_origin=owners[0]['clock_origin_sim_absolute_s'] if owners else None
    exploration_events=events['mission']
    finishes=[e for e in exploration_events if e['event_type']=='exploration_finished']
    starts=[s for s in states if s.get('phase')=='EXPLORING']
    handovers=[s for s in states if s.get('phase')=='DELIVERING']
    submitted=[e for e in exploration_events if e['event_type']=='exploration_goal_submitted']
    poses=[e for e in exploration_events if e['event_type']=='exploration_goal_pose']
    first_motion=min([e['timestamp']+mission_origin for e in poses],default=120) if mission_origin is not None else 0
    alignment=None
    for g in sorted(truth,key=lambda g:g['stamp']):
        t=g['stamp']
        if not 0<t<min(first_motion,120):continue
        odo=min(odometry,key=lambda o:abs(o[0]-t),default=None)
        if odo is None or abs(odo[0]-t)>0.1 or odo[1]>0.01 or odo[2]>0.01:continue
        try:mapped=tf.lookup_transform('map','base_footprint',Time(seconds=t)).transform
        except Exception:continue
        angle=g['yaw']-yaw(mapped.rotation);c,s=math.cos(angle),math.sin(angle)
        x=g['x']-(c*mapped.translation.x-s*mapped.translation.y)
        y=g['y']-(s*mapped.translation.x+c*mapped.translation.y)
        alignment={'world_from_map':[x,y,angle],'registration_sim_absolute_s':t,
            'truth':g,'mapped_pose':[mapped.translation.x,mapped.translation.y,yaw(mapped.rotation)],
            'odom_sample':odo,'first_navigation_goal_sim_absolute_s':first_motion,
            'method':'Earliest recorded stationary same-stamp ground truth and map->base_footprint before first navigation goal. Frozen once; no later fitting.'}
        save(run/'offline-alignment.json',alignment);break
    terminal={}
    for s in statuses:
        if s['state'] in ('DELIVERED','FAILED','CANCELLED','ADMISSION_REJECTED') and s['request_id'] not in terminal:terminal[s['request_id']]=s
    labels_path=run/'manual-destinations.json'
    labels=json.loads(labels_path.read_text()) if labels_path.exists() else {}
    bounds=json.loads((ROOT/'ros2_ws/src/carehome_navigation/config/room_goals.json').read_text())['evaluation_only_world_bounds']
    arrivals={}
    for request,s in terminal.items():
        if s['state']!='DELIVERED' or delivery_origin is None:continue
        when=s['timestamp']+delivery_origin
        eligible=[g for g in truth if g['stamp']<=when and g['receipt']<=s['receipt_sim_absolute_s']]
        if not eligible:continue
        g=max(eligible,key=lambda g:g['stamp']);age=when-g['stamp']
        a={'request_id':request,'destination':s['destination_id'],'delivered_sim_absolute_s':when,
           'sample':g,'sample_age_s':age,'observation_valid':0<=age<=0.25,
           'point_error_m':None,'within_strict_0_20_m':None,'inside_room':None}
        b=bounds.get(s['destination_id'])
        if b and a['observation_valid']:a['inside_room']=b['x_min']<=g['x']<=b['x_max'] and b['y_min']<=g['y']<=b['y_max']
        goal=labels.get('destinations',{}).get(s['destination_id'])
        if goal and alignment and a['observation_valid']:
            x,y,angle=alignment['world_from_map'];c,si=math.cos(angle),math.sin(angle)
            gx=x+c*goal['x']-si*goal['y'];gy=y+si*goal['x']+c*goal['y']
            error=math.hypot(g['x']-gx,g['y']-gy)
            a.update(actual_label_map=goal,target_world=[gx,gy],point_error_m=error,within_strict_0_20_m=error<=0.2)
        arrivals[request]=a
    goal_results={e['attempt_id']:e for e in exploration_events if e['event_type']=='nav2_result'}
    result_counts=Counter(str(e['details'].get('status')) for e in goal_results.values())
    request_list={r['request_id']:r for r in requests}
    rejected={e['attempt_id'] for e in exploration_events if e['event_type']=='exploration_goal_rejected'}
    delivered=[s for s in terminal.values() if s['state']=='DELIVERED']
    matching=[]
    for s in delivered:
        matching.append(any(e['event_type']=='nav2_result' and e['request_id']==s['request_id']
            and e['attempt_id']==s['attempt_id'] and e['details'].get('status')==4 and e['details'].get('error_code')==0
            for e in events['delivery']))
    handover=bool(handovers and any(o['ready'] for o in owners))
    all_verified=len(delivered)==3 and all(matching) and len(arrivals)==3 and all(a['inside_room'] is True for a in arrivals.values())
    stopped=[s for s in states if s.get('phase')=='STOPPED']
    outcome=finishes[0]['details'].get('outcome') if finishes else (stopped[0].get('exploration_outcome') if stopped else None)
    required=['/clock','/map','/scan','/odom','/tf','/tf_static','/simulation/ground_truth','/mission/events','/mission/state','/delivery/ownership']
    missing=[t for t in required if not counts[t]]
    if handover:missing += [t for t in ['/delivery/requests','/delivery/events','/delivery/status'] if not counts[t]]
    audit={'mission_id':run.name,'frozen_commit':json.loads((run/'manifest.json').read_text())['frozen_commit'],
        'robot':'carehome_delivery_robot','mission_clock_origin_sim_s':mission_origin,
        'delivery_clock_origin_sim_s':delivery_origin,'phase_transitions':states,
        'exploration_finished':finishes,'exploration_outcome':outcome,
        'exploration_goals_attempted':len({e['attempt_id'] for e in submitted}),
        'exploration_goal_poses':len({e['attempt_id'] for e in poses}),
        'exploration_goal_results_by_nav2_status':dict(result_counts),'exploration_goals_rejected':len(rejected),
        'handover':handover,'requests':list(request_list.values()),'terminal_statuses':terminal,
        'latest_delivery_statuses':{s['request_id']:s for s in statuses},
        'delivery_nav2_results_by_status':dict(Counter(str(x['details'].get('status')) for x in
            {v['attempt_id']:v for v in events['delivery'] if v['event_type']=='nav2_result'}.values())),
        'delivered_count':len(delivered),'matching_nav2_success':matching,'physical_arrivals':arrivals,
        'full_mission_success':handover and all_verified,'missing_required_topics':missing,
        'startup_alignment_available':alignment is not None,'scan_configuration':scans,
        'recording_bytes':sum(p.stat().st_size for p in (run/'bag').rglob('*') if p.is_file()),
        'topic_manifest':{t:{'type':types.get(t),'count':n,'first_receipt_sim_s':ranges[t][0]/1e9,'last_receipt_sim_s':ranges[t][1]/1e9} for t,n in counts.items() if n},
        'delivery_order':[s['destination_id'] for s in sorted(delivered,key=lambda s:s['timestamp'])]}
    if stopped:
        audit['first_stopped_state']=stopped[0]
    surveys=[e for e in exploration_events if e['event_type']=='frontier_survey']
    if surveys:audit['last_observed_frontier_cells']=surveys[-1]['details'].get('frontier_cells')
    if starts:
        # Mission state events supply the event clock; receipt delays are kept separately.
        start_events=[e for e in exploration_events if e['event_type']=='mission_state' and e['details'].get('phase')=='EXPLORING']
        if start_events:
            audit['exploration_start_sim_absolute_s']=start_events[0]['timestamp']+mission_origin
            if finishes:
                audit['exploration_duration_sim_s']=finishes[0]['timestamp']-start_events[0]['timestamp']
            elif stopped:
                audit['observed_exploration_until_stop_sim_s']=stopped[0]['receipt_sim_absolute_s']-audit['exploration_start_sim_absolute_s']
                audit['exploration_duration_censored']=True
    save(run/'offline-mission-audit.json',audit)
    for name,records in events.items():
        with (run/(name+'-events.jsonl')).open('w') as f:
            for record in records:f.write(json.dumps(record)+'\n')
    cutoffs={}
    if finishes:cutoffs['exploration-end-map-verified']=finishes[0]['timestamp']+mission_origin
    he=[e for e in exploration_events if e['event_type']=='mission_state' and e['details'].get('phase')=='DELIVERING']
    if he:cutoffs['handover-map-verified']=he[0]['timestamp']+mission_origin
    if terminal and delivery_origin is not None and len(terminal)==3:
        cutoffs['termination-map-verified']=max(s['timestamp']+delivery_origin for s in terminal.values())
    elif states:
        stop_event=next((x for x in exploration_events if x['event_type']=='mission_state' and x['details'].get('phase')=='STOPPED'),None)
        cutoffs['termination-map-verified']=(stop_event['timestamp']+mission_origin if stop_event else states[-1]['receipt_sim_absolute_s'])
    bag=reader(run/'bag');bag.set_filter(rosbag2_py.StorageFilter(topics=['/map']));maps={}
    map_type=get_message('nav_msgs/msg/OccupancyGrid')
    while bag.has_next():
        _,data,ns=bag.read_next();m=deserialize_message(data,map_type)
        for name,cutoff in cutoffs.items():
            if ns/1e9<=cutoff and stamp(m.header.stamp)<=cutoff:maps[name]=(m,ns)
    for name,(m,ns) in maps.items():export_map(run,name,m,ns,cutoffs[name])
    print(json.dumps({k:v for k,v in audit.items() if k not in ('topic_manifest','phase_transitions','exploration_finished','requests','terminal_statuses')},indent=2))
    rclpy.try_shutdown()
    if missing or not alignment:sys.exit(2)

if __name__=='__main__':main()

#!/usr/bin/env python3
"""Scratch: every 60 s save the SLAM map, the mission's selection costmap, the robot pose and the
mission state to snap-<t>.json (about 1 MB each), so the readiness route check can be replayed offline.
Stops by itself if the folder passes 400 MB."""
import json, sys, time, os
from pathlib import Path
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from carehome_interfaces.msg import DecisionEvent
from carehome_task_manager.node import durable_qos
out = Path(sys.argv[1]); limit = float(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
rclpy.init(); node = rclpy.create_node('e2e_snap')
last = {}
def grid(m): return dict(stamp=m.header.stamp.sec + m.header.stamp.nanosec / 1e9, frame=m.header.frame_id,
                         resolution=m.info.resolution, width=m.info.width, height=m.info.height,
                         origin=[m.info.origin.position.x, m.info.origin.position.y], data=list(m.data))
def costmap(m): return dict(stamp=m.header.stamp.sec + m.header.stamp.nanosec / 1e9, frame=m.header.frame_id,
                            resolution=m.metadata.resolution, width=m.metadata.size_x, height=m.metadata.size_y,
                            origin=[m.metadata.origin.position.x, m.metadata.origin.position.y], data=list(m.data))
node.create_subscription(OccupancyGrid, '/map', lambda m: last.__setitem__('map', grid(m)), durable_qos())
node.create_subscription(Costmap, 'mission/selection_costmap', lambda m: last.__setitem__('selection', costmap(m)), durable_qos(10))
node.create_subscription(String, 'mission/state', lambda m: last.__setitem__('state', json.loads(m.data)), durable_qos())
events = open(out / 'mission_events.jsonl', 'a')
node.create_subscription(DecisionEvent, 'mission/events', lambda m: events.write(json.dumps(dict(
    t=m.timestamp, type=m.event_type, details=m.details_json)) + '\n'), durable_qos(100))
# Plan step 0: why goals abort (String JSON audits) and what the safety layer did.
audits = open(out / 'audits.jsonl', 'a')
def audit(topic):
    def callback(m):
        audits.write(json.dumps(dict(topic=topic, wall=time.monotonic(), data=m.data[:2000])) + '\n')
    return callback
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for topic in ('/mission/path_validation', '/mission/transition_state'):
    node.create_subscription(String, topic, audit(topic), latched)
try:
    from nav2_msgs.msg import CollisionMonitorState
    last_cm = {}
    def on_cm(m):
        key = (m.action_type, m.polygon_name)
        if last_cm.get('k') != key:
            last_cm['k'] = key
            audits.write(json.dumps(dict(topic='collision_monitor_state', wall=time.monotonic(),
                                         action=m.action_type, polygon=m.polygon_name)) + '\n')
    node.create_subscription(CollisionMonitorState, '/collision_monitor_state', on_cm, 10)
except ImportError:
    pass
track = open(out / 'truth_track.jsonl', 'a')   # the robot's true position about once a second
def on_truth(m):
    for t in m.transforms:
        if t.child_frame_id == 'carehome_robot':
            last['truth'] = [t.transform.translation.x, t.transform.translation.y]
            now = time.monotonic()
            if now - last.get('tracked', 0.0) >= 1.0:
                last['tracked'] = now
                track.write(json.dumps([round(now - start, 1), round(last['truth'][0], 3), round(last['truth'][1], 3)]) + '\n')
node.create_subscription(TFMessage, '/simulation/ground_truth', on_truth, 10)
start = time.monotonic(); nxt = 30
while time.monotonic() - start < limit:
    rclpy.spin_once(node, timeout_sec=0.2)
    if time.monotonic() - start >= nxt:
        nxt += 60; events.flush(); audits.flush(); track.flush()
        size = sum(f.stat().st_size for f in out.iterdir() if f.is_file())
        if size > 400e6:
            print('snapshot folder over 400 MB, stopping', flush=True); break
        name = out / f'snap-{int(time.monotonic() - start):05d}.json'
        name.write_text(json.dumps({k: last.get(k) for k in ('map', 'selection', 'state', 'truth')}))
events.close(); audits.close(); track.close()

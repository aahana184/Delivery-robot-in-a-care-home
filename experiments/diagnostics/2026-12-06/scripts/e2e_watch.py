#!/usr/bin/env python3
"""Scratch: watch mission/state and delivery/status; print every 30 s; stop when all requests finish."""
import json, sys, time
import rclpy
from std_msgs.msg import String
from carehome_interfaces.msg import DeliveryStatus
from carehome_task_manager.node import durable_qos
limit = float(sys.argv[1])
rclpy.init(); node = rclpy.create_node('e2e_watch')
state, statuses, phases = {}, {}, []
def on_state(m):
    try:
        d = json.loads(m.data); state.update(d)
        if not phases or phases[-1][0] != d.get('phase'): phases.append((d.get('phase'), round(time.monotonic() - t0)))
    except Exception: pass
def on_status(m): statuses[m.request_id] = (m.destination_id if hasattr(m, 'destination_id') else '', m.state, round(m.timestamp, 1))
node.create_subscription(String, 'mission/state', on_state, durable_qos())
node.create_subscription(DeliveryStatus, 'delivery/status', on_status, durable_qos(100))
t0 = time.monotonic(); nxt = 0
while time.monotonic() - t0 < limit:
    rclpy.spin_once(node, timeout_sec=0.2)
    if time.monotonic() - t0 >= nxt:
        nxt += 30
        print(json.dumps({'t': round(time.monotonic() - t0), 'phase': state.get('phase'), 'outcome': state.get('exploration_outcome'),
                          'reason': state.get('reason'), 'rejection': state.get('last_readiness_rejection'),
                          'destinations': (state.get('destinations') or '')[:120], 'requests': statuses}), flush=True)
    if len(statuses) >= 3 and all(s[1] in ('DELIVERED', 'FAILED', 'CANCELLED', 'REJECTED') for s in statuses.values()):
        break
    if state.get('phase') == 'STOPPED' and time.monotonic() - t0 > 60:
        break
print(json.dumps({'final': state, 'phases': phases, 'requests': statuses})[:4000], flush=True)

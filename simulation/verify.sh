#!/usr/bin/env bash
set -eo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/ros2_ws/install/setup.bash"
cd "$repo_dir"
exec python3 - <<'PY'
from pathlib import Path
import os
import signal
import subprocess
import tempfile
import time
import uuid

import rclpy

# Never measure another interactive simulator, or send it test motion commands.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('CAREHOME_TEST_DOMAIN_ID', '75')
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['GZ_PARTITION'] = 'carehome-smoke-' + uuid.uuid4().hex
rclpy.init()
probe = rclpy.create_node('simulation_domain_check')
try:
    until = time.monotonic() + 2
    while time.monotonic() < until:
        rclpy.spin_once(probe, timeout_sec=0.1)
    others = [name for name, _ in probe.get_node_names_and_namespaces()
              if name != probe.get_name()]
    if others:
        raise RuntimeError('Test ROS domain is occupied; set CAREHOME_TEST_DOMAIN_ID to a free domain: '
                           + repr(others))
finally:
    probe.destroy_node()
    rclpy.shutdown()


def interrupted(signum, frame):
    raise SystemExit(128 + signum)


for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, interrupted)


def stop(process):
    if process is None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            if sig == signal.SIGINT:
                os.kill(process.pid, sig)  # launch forwards the interrupt
            else:
                os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                process.wait()
                return
            time.sleep(0.1)
    raise RuntimeError('Verification process group did not stop: ' + str(process.pid))


logs = Path(tempfile.mkdtemp(prefix='gazebo-smoke.', dir='ros2_ws/log'))
launch = smoke = None
try:
    with (logs / 'launch.log').open('w') as output, (logs / 'smoke.log').open('w') as result:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'carehome_simulation', 'simulation.launch.py', 'gui:=false'],
            stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        smoke = subprocess.Popen(
            ['ros2', 'run', 'carehome_simulation', 'simulation_smoke_test'],
            stdout=result, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + 180
        while smoke.poll() is None:
            if launch.poll() is not None:
                raise RuntimeError('Launched simulation exited before verification finished')
            if time.monotonic() > deadline:
                raise RuntimeError('Gazebo smoke test exceeded 180 seconds')
            time.sleep(0.1)
        if smoke.returncode or launch.poll() is not None:
            raise RuntimeError('Gazebo smoke or launched simulation failed')
    print((logs / 'smoke.log').read_text(), end='', flush=True)
except BaseException:
    for name in ('launch.log', 'smoke.log'):
        print((logs / name).read_text(), flush=True)
    raise
finally:
    # Enter cleanup on TERM as well as normal completion; reap both process groups.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    try:
        stop(smoke)
    finally:
        stop(launch)
    print('Gazebo smoke logs:', logs, flush=True)
PY

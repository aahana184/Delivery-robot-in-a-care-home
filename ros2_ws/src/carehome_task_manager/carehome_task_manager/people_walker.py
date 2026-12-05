"""Moves the S2 people along the corridor in Gazebo (world care_home_people).

Start it after Gazebo, in the simulator's GZ_PARTITION. Stop with Ctrl-C.
"""
import argparse
import subprocess
import sys
import time

from carehome_task_manager.people_motion import WALKERS, position_at

Z = 0.85
MAX_PENDING = 20

def set_pose_command(world, name, x, y):
    return ['gz', 'service', '-s', f'/world/{world}/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reqtype', 'gz.msgs.Boolean',
            '--timeout', '300',
            '--req', f'name: "{name}" position: {{x: {x:.3f} y: {y:.3f} z: {Z}}}']


def main(argv=None):
    parser = argparse.ArgumentParser(description='Move the S2 people in Gazebo.')
    parser.add_argument('--world', default='carehome')
    parser.add_argument('--rate', type=float, default=4.0, help='updates per second')
    args = parser.parse_args(argv)
    period = 1.0 / args.rate
    start = time.monotonic()
    pending = []
    print(f'moving {len(WALKERS)} people in world {args.world}; Ctrl-C to stop', flush=True)
    try:
        while True:
            t = time.monotonic() - start
            pending = [p for p in pending if p.poll() is None]
            if len(pending) < MAX_PENDING:
                for walker in WALKERS:
                    x, y = position_at(walker, t)
                    pending.append(subprocess.Popen(
                        set_pose_command(args.world, walker.name, x, y),
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
            time.sleep(period)
    except KeyboardInterrupt:
        return 0
    except OSError as error:
        print(f'people_walker: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
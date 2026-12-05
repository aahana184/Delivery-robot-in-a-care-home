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
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '300',
            '--req', f'name: "{name}" position: {{x: {x:.3f} y: {y:.3f} z: {Z}}}']


def place_people_at_start(world):
    """Put every person at its start once; return None if Gazebo accepted, else why not."""
    for walker in WALKERS:
        x, y = position_at(walker, 0.0)
        command = set_pose_command(world, walker.name, x, y)
        command[command.index('--timeout') + 1] = '3000'
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=10)
        except subprocess.TimeoutExpired:
            return f'gz did not answer for {walker.name} within 10 s'
        if done.returncode != 0 or 'data: true' not in done.stdout:
            return (done.stderr.strip() or done.stdout.strip()
                    or f'gz exited with code {done.returncode}')
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description='Move the S2 people in Gazebo.')
    parser.add_argument('--world', default='carehome')
    parser.add_argument('--rate', type=float, default=4.0, help='updates per second')
    parser.add_argument('--wait-s', type=float, default=30.0,
                        help='how long to keep trying to reach Gazebo at start-up')
    args = parser.parse_args(argv)
    period = 1.0 / args.rate
    # Without this check a wrong gz call, world or GZ_PARTITION leaves the people
    # standing still with no error.
    give_up = time.monotonic() + args.wait_s
    try:
        problem = place_people_at_start(args.world)
        while problem and time.monotonic() < give_up:
            time.sleep(2.0)
            problem = place_people_at_start(args.world)
    except OSError as error:
        problem = str(error)
    if problem:
        print(f'people_walker: could not move the people in world {args.world}: {problem}. '
              'Is Gazebo running world care_home_people in this GZ_PARTITION?', file=sys.stderr)
        return 2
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
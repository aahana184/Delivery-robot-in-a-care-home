"""Bounded velocity/fixture tests; not autonomous navigation or localisation.

Run in the sourced Jazzy container. Pose resets isolate individual tests. Ground
truth is used only for fixture placement, physical assertions and a LiDAR oracle.
No map, navigation goals, room resolver or controller receives these coordinates.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET


def box_range(box, x, y, angle):
    """Ray/AABB intersection distance, or infinity for a miss."""
    near, far = 0.0, math.inf
    for lo, hi, origin, direction in (
        (box[0], box[1], x, math.cos(angle)),
        (box[2], box[3], y, math.sin(angle)),
    ):
        if abs(direction) < 1e-9:
            if not lo <= origin <= hi:
                return math.inf
            continue
        entry, exit_ = sorted(((lo-origin)/direction, (hi-origin)/direction))
        near, far = max(near, entry), min(far, exit_)
        if near > far:
            return math.inf
    return near


def obstacles(share, blocked, lidar_height=0.18):
    """Read the local fixture geometry, never a navigation occupancy map."""
    result = []
    for model in ('care_home', 'doorway_trolley') if blocked else ('care_home',):
        root = ET.parse(share / 'models' / model / 'model.sdf').getroot()
        for link in root.findall('model/link'):
            x, y, z, *_ = map(float, link.findtext('pose').split())
            for collision in link.findall('collision'):
                text = collision.findtext('geometry/box/size')
                if not text:
                    continue  # trolley wheels lie below the LiDAR plane
                sx, sy, sz = map(float, text.split())
                if z-sz/2 < lidar_height < z+sz/2:
                    result.append((link.get('name'), (x-sx/2, x+sx/2, y-sy/2, y+sy/2)))
    return result


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def angle_delta(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def stop_group(process):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            if sig == signal.SIGINT:
                os.kill(process.pid, sig)
            else:
                os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                process.wait()
                return
            time.sleep(.1)
    raise RuntimeError('simulation process group survived cleanup')


class LayoutCheck:
    def __init__(self, process, geometry, robot):
        from carehome_simulation.smoke_test import SimulationProbe
        self.node = SimulationProbe()
        self.robot = robot            # robots.json profile of the robot under test
        self.process = process
        self.geometry = geometry
        self.results = []
        self.last_command = 0.0

    def wait(self, condition, command=(0.0, 0.0), sim_limit=40):
        import rclpy
        wall_end = time.monotonic()+70
        sim_start = self.node.sim_time
        while not condition():
            if self.process.poll() is not None:
                raise RuntimeError('launched simulation exited')
            if time.monotonic() > wall_end or self.node.sim_time-sim_start > sim_limit:
                raise RuntimeError('bounded motion/data wait timed out')
            if time.monotonic()-self.last_command > .1:
                self.node.command(*command)
                self.last_command = time.monotonic()
            rclpy.spin_once(self.node, timeout_sec=.03)

    def spin_for(self, seconds, command=(0.0, 0.0)):
        start = self.node.sim_time
        counts = self.node.counts.copy()
        self.wait(lambda: self.node.sim_time-start >= seconds, command, seconds+2)
        if any(b-a < 2 for a,b in zip(counts, self.node.counts)):
            raise RuntimeError('stale scan/odom/truth during measurement')
        stamps = [self.node.scan.header.stamp, self.node.odom.header.stamp]
        times = [s.sec+s.nanosec/1e9 for s in stamps]+[self.node.truth_stamp]
        if any(t <= start or abs(self.node.sim_time-t) > 1 for t in times):
            raise RuntimeError('timestamps do not follow simulation time')
        from carehome_simulation.checks import check_pose
        for pose in self.node.truth_samples[-10:]:
            q = pose.rotation
            check_pose(pose.translation.z, q.x, q.y, q.z, q.w)

    def position(self):
        p = self.node.truth.translation
        return p.x, p.y

    def scan_check(self, label):
        self.spin_for(1)
        scan = self.node.scan
        x, y = self.position()
        theta = yaw(self.node.truth.rotation)
        # LiDAR origin relative to base_footprint (the Burger's is 32 mm behind it).
        from carehome_simulation.robots import lidar_origin
        x, y = lidar_origin(self.robot, x, y, theta)
        matches = count = 0
        seen = set()
        for i, actual in enumerate(scan.ranges):
            a = theta+scan.angle_min+i*scan.angle_increment
            name, predicted = min(((name, box_range(box,x,y,a)) for name,box in self.geometry),
                                  key=lambda item:item[1])
            if .2 < predicted < scan.range_max-.1:
                count += 1
                matches += math.isfinite(actual) and abs(actual-predicted) < .10
                seen.add(name)
        if count < 80 or matches/count < .95:
            raise RuntimeError(f'{label}: LiDAR disagrees with geometry: {matches}/{count}')
        front = [scan.ranges[i] for i in (0,1,len(scan.ranges)-1)]
        forward = statistics.median(front)
        result = {'check':label, 'lidar_matching_rays':matches, 'compared_rays':count,
                  'seen_surfaces':sorted(seen),
                  'front_range_m':forward if math.isfinite(forward) else None}
        self.results.append(result)
        print(json.dumps(result), flush=True)
        return forward

    def place(self, x, y, heading=0):
        self.spin_for(.5)
        spawn_z = self.robot['spawn_z_m']
        request = (f'name: "carehome_robot", position: {{x: {x}, y: {y}, z: {spawn_z}}}, '
                   f'orientation: {{z: {math.sin(heading/2)}, w: {math.cos(heading/2)}}}')
        result = subprocess.run(['gz','service','-s','/world/carehome/set_pose',
                                 '--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean',
                                 '--timeout','2000','--req',request],
                                capture_output=True,text=True,timeout=5)
        if result.returncode or 'data: true' not in result.stdout:
            raise RuntimeError('fixture reset failed: '+result.stdout+result.stderr)
        self.spin_for(1)
        if math.dist(self.position(), (x,y)) > .05:
            raise RuntimeError('robot did not settle at test fixture pose')

    def drive(self, metres):
        odom = self.node.odom.pose.pose.position
        initial_odom = (odom.x, odom.y)
        initial_truth = self.position()
        self.wait(lambda: math.dist(initial_odom, (self.node.odom.pose.pose.position.x,
                                                   self.node.odom.pose.pose.position.y)) >= metres,
                  (.18,0), metres/.18+3)
        self.node.command()
        self.spin_for(.6)
        moved = math.dist(initial_truth,self.position())
        if abs(moved-metres) > .08:
            raise RuntimeError(f'doorway motion failed: physical {moved:.3f}, commanded {metres:.3f}')
        return moved

    def turn(self, radians):
        initial = yaw(self.node.odom.pose.pose.orientation)
        physical = yaw(self.node.truth.rotation)
        point = self.position()
        self.wait(lambda: abs(angle_delta(yaw(self.node.odom.pose.pose.orientation),initial))
                  >= radians, (0,.5), radians/.5+3)
        self.node.command()
        self.spin_for(.6)
        turned = abs(angle_delta(yaw(self.node.truth.rotation),physical))
        if abs(turned-radians) > .08 or math.dist(point,self.position()) > .06:
            raise RuntimeError('in-place turn collided or drifted')
        return turned

    def contact(self, label, x, y, surface_x):
        self.place(x,y)
        self.scan_check(label+'_approach')
        # Continue a small forward command against the static surface, then stop.
        self.spin_for(6,(.12,0))
        before = self.position()
        self.spin_for(1,(.12,0))
        after = self.position()
        self.node.command()
        self.spin_for(.6)
        # Stopped with its front face at the surface: centre one front-extent short of it.
        from carehome_simulation.robots import contact_window
        nearest, farthest = contact_window(self.robot, surface_x)
        if not nearest < after[0] < farthest or math.dist(before,after) > .02:
            raise RuntimeError(label+': collision did not stop physical motion')
        result = {'check':label, 'surface_x':surface_x, 'robot_x':after[0],
                  'drift_under_command_m':math.dist(before,after)}
        self.results.append(result)
        print(json.dumps(result),flush=True)

    def run(self, blocked, screenshot=None):
        self.wait(lambda: self.node.scan is not None and self.node.odom is not None
                  and self.node.truth is not None and self.node.sim_time > 0
                  and self.node.publisher.get_subscription_count() > 0)
        self.spin_for(2)
        if math.dist(self.position(),(-3.1,-4)) > .05:
            raise RuntimeError('normal spawn is not in clear nurse station')
        self.scan_check('nurse_station_spawn')
        if screenshot:
            from PIL import ImageGrab
            self.spin_for(4)
            ImageGrab.grab(xdisplay=':99').save(screenshot)
        self.drive(3.1)  # actual passage from nurse station through its doorway
        self.turn(math.pi/2)
        self.scan_check('corridor_walls')
        # Independent doorway trials; resets are test fixtures, never a mission.
        for room,y in ((1,-4),(2,0),(3,4)):
            if blocked and room==2:
                continue
            self.place(0,y)
            front = self.scan_check(f'room_{room}_open_door')
            if math.isfinite(front):
                raise RuntimeError('unexpected barrier in nominal open doorway')
            moved = self.drive(2.5)
            self.scan_check(f'room_{room}_bed')
            turned = self.turn(math.pi/2)
            result = {'check':f'room_{room}_passage_and_turn',
                      'physical_distance_m':moved, 'turn_rad':turned}
            self.results.append(result)
            print(json.dumps(result),flush=True)
        self.place(0,4,math.pi)
        self.drive(2.8)
        self.scan_check('kitchen_counter')
        self.contact('wall_collision', .6,-2,1.2)
        self.contact('bed_collision',3.1,-4,3.7)
        if blocked:
            self.contact('room_2_trolley_collision',.4,0,1.0)
        self.node.command()
        return {'passed':True,'world':'care_home_blocked' if blocked else 'care_home',
                'robot':self.robot['name'],
                'mode':'bounded velocity fixture tests, not autonomous navigation',
                'checks':self.results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui',action='store_true',help='also display both worlds and save screenshots')
    args = parser.parse_args()
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from carehome_simulation.robots import robot_profile
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('CAREHOME_LAYOUT_TEST_DOMAIN_ID','76')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = 'carehome-layout-'+uuid.uuid4().hex
    logs = Path(tempfile.mkdtemp(prefix='carehome-layout.',dir='ros2_ws/log'))
    share = Path(get_package_share_directory('carehome_simulation'))
    robot = robot_profile()   # default robot, or CAREHOME_ROBOT
    rclpy.init()
    probe = rclpy.create_node('carehome_layout_domain_check')
    try:
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            rclpy.spin_once(probe,timeout_sec=.1)
        if any(name != probe.get_name() for name,_ in probe.get_node_names_and_namespaces()):
            raise RuntimeError('test domain occupied; choose CAREHOME_LAYOUT_TEST_DOMAIN_ID')
    finally:
        probe.destroy_node()
    def interrupted(signum, frame):
        raise SystemExit(128+signum)
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,interrupted)
    try:
        for blocked in (False, True):
            world = 'care_home_blocked' if blocked else 'care_home'
            with (logs/(world+'.log')).open('w') as output:
                launch = subprocess.Popen(['ros2','launch','carehome_simulation','simulation.launch.py',
                                           'world:='+world, 'robot:='+robot['name'],
                                           'gui:='+str(args.gui).lower()],
                                          stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                check = None
                try:
                    check = LayoutCheck(launch,obstacles(share,blocked,robot['lidar_offset_m'][2]),robot)
                    screenshot = None
                    if args.gui:
                        Path('simulation/outputs').mkdir(exist_ok=True)
                        screenshot = Path('simulation/outputs')/(world+'.png')
                    result = check.run(blocked,screenshot)
                    (logs/(world+'.json')).write_text(json.dumps(result,indent=2)+'\n')
                    print(f'PASS: {world}',flush=True)
                finally:
                    if check:
                        check.node.command()
                        check.node.destroy_node()
                    stop_group(launch)
    finally:
        rclpy.try_shutdown()
        print('Care-home test logs:',logs,flush=True)


if __name__ == '__main__':
    main()

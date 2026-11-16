# Gazebo simulation

ROS 2 Jazzy uses [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/).
The existing Ubuntu 24.04 arm64 Dev Container supplies the packaged TurtleBot3
Burger, its differential drive, LiDAR and odometry. All new geometry is local.

## Build and launch

With Docker Desktop running, reopen this repository in its VS Code Dev Container.
From the repository root inside the container:

```bash
bash .devcontainer/setup.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 launch carehome_simulation simulation.launch.py world:=care_home gui:=true
```

Open [the browser desktop](http://localhost:6080/vnc.html?autoconnect=true&resize=scale)
on the Mac. The container starts noVNC on loopback port 6080 and renders with
software OpenGL. No additional host display installation is needed. Stop the
launch with Ctrl-C before choosing another world:

```bash
# Optional static trolley blocking only Room 2:
ros2 launch carehome_simulation simulation.launch.py world:=care_home_blocked gui:=true
# Original regression world (also the default if world is omitted):
ros2 launch carehome_simulation simulation.launch.py world:=minimal_room gui:=true
```

Use `gui:=false` for headless runs. Both care-home variants share the same layout;
the normal variant has all routes open. No navigation map is generated or loaded.

## Sensor-based mapping

After changing dependencies, rebuild/reopen the Dev Container to install them.
To update an already running container instead, run `sudo apt-get update`,
`rosdep update --rosdistro jazzy`, then
`rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro jazzy -y` and
`bash .devcontainer/setup.sh` inside it. No host ROS installation is needed.

From a sourced container terminal, with other simulation/mapping launches stopped:

```bash
export ROS_DOMAIN_ID=74
ros2 launch carehome_simulation mapping.launch.py world:=care_home rviz:=true gui:=false
```

RViz appears on the existing browser desktop, showing the sensor-built map,
robot, red LiDAR points and transforms in fixed frame `map`. Mouse-wheel zoom
helps inspect walls/doorways. `rviz:=false` runs headlessly; `gui` independently
controls Gazebo's existing GUI. Each mapping launch starts without a supplied
map or saved SLAM session. Simulation-only and delivery-mock launches are unchanged.

In a second container terminal at the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true -p speed:=0.1 -p turn:=0.25
```

Focus that terminal: `i` drives forward, `j`/`l` turn and `k` stops. Press `k`
before leaving the terminal; Ctrl-C also publishes zero and exits. This installed
teleop version does not provide a key timeout. Drive manually while watching
clearance; this is an integration test, not autonomous exploration. To restart
fresh, stop teleop, stop the mapping launch with Ctrl-C, then run the same launch.
Do not run AMCL or a second mapper alongside it.

Automated mapping verification, from the sourced repository root:

```bash
python3 simulation/verify_mapping.py --rviz
RUN_MAPPING_INTEGRATION=1 python3 -m unittest tests.test_mapping_runtime -v
```

This uses isolated domain 86 (`CAREHOME_MAPPING_TEST_DOMAIN_ID` overrides it) and
unique Gazebo partitions, refusing an occupied domain. A fixed, known-clear
`care_home` fixture moves at 0.1 m/s through the nurse exit/corridor and into
Room 2, with wheel-odometry bounds, fresh LiDAR clearance checks, deadlines and
zero commands on completion/interruption. It never teleports or reads geometry
or ground truth. It checks observed occupancy growth, scan/map alignment,
time-stamped TF, individual TF publisher IDs and a second fresh map. Omit
`--rviz` for headless checks. Results are under ignored `ros2_ws/log/mapping-check.*`;
raw RViz screenshots are under `simulation/outputs/mapping_*.png`. The separate
opt-in runtime test interrupts an active drive and requires a received zero
command before ROS shutdown and no remaining launch/observer process groups. A first-map
software-OpenGL shader diagnostic can appear even when the map renders; inspect
the actual display and status. This setup was visually inspected with map/scan
alignment; it produces a partial map, not a complete autonomous mission.

Abdul's mapping boundary and readiness conditions are in the
[interface guide](../docs/interfaces.md#mapping-interface-for-nav2).

## Layout and clearance

| Space | Clear dimensions / arrangement |
| --- | --- |
| Main corridor | 2.4 m wide, 12 m long, north–south |
| Resident rooms | East side; at least 3.6 × 3.85 m each |
| Resident doorways | 1.2 m clear width; centres at y = -4, 0, 4 for Rooms 1, 2, 3 |
| Nurse station | Southwest; 3.6 × 5.925 m, 1.6 m entrance; blue counter/zone |
| Kitchen/loading | Northwest; 3.6 × 5.925 m, 1.6 m entrance; tan counter/zone |

The installed robot's collision envelope is approximately 0.14 × 0.178 m. A
centred doorway passage leaves about 0.51 m on each side; layout checks use a
more conservative 0.4 m swept diameter. Beds leave at least 2.35 m between their
front face and the resident corridor wall. Walls are 0.15 m thick and 1 m high;
solid beds (0.5 m high) and counters (0.7 m high) intersect the LiDAR plane.
Visible solids have matching collision shapes. A continuous floor at z=0 has
no doorway thresholds; coloured floor zones are visual-only markings.

The robot spawns facing east at (-3.1, -4, 0.02) in the clear nurse station.
The optional 0.55 × 1.3 m trolley is centred at (1.275, 0), overlapping Room 2's
jambs while leaving 2.2 m of corridor clear. It is static and disabled in the
normal world. These coordinates describe simulation fixtures, not robot knowledge.
Ground truth remains diagnostic-only under the [simulation contract](../docs/interfaces.md#simulation-boundary).

## Checks

After sourcing the setup files above, from the repository root:

```bash
python3 -m unittest discover -v
python3 simulation/check_care_home.py --gui
bash simulation/verify.sh
bash .devcontainer/verify.sh
```

The care-home checker tests both variants on isolated ROS domain 76 with a unique
Gazebo partition (override with `CAREHOME_LAYOUT_TEST_DOMAIN_ID` if occupied).
It checks spawn stability, LiDAR against local wall/furniture geometry, passage
and 90° turning in every open resident room, nurse/kitchen access, and physical
wall/bed/trolley contact. It resets the robot between bounded velocity trials;
this is not autonomous navigation. Ground truth checks physical outcomes and
the sensor oracle; it never supplies controller localisation or destinations.
Omit `--gui` for headless checks. GUI runs save raw desktop screenshots under
ignored `simulation/outputs/`; inspect them separately from movement results.
Logs and measured results are in ignored `ros2_ws/log/carehome-layout.*`.

The existing Gazebo verifier still tests only the original minimal world on
domain 75. The delivery verifier runs the Python suite and ROS mock action test
on domain 74; no colcon package tests are registered. All simulation nodes use
simulation time. The simulation-only launch does not start SLAM; the mapping
launch adds SLAM/RViz only. Exploration, Nav2 and adaptive scheduling are not launched.
Manual driving uses `/cmd_vel`; send zero before leaving a session because the
minimal robot has no command watchdog. Do not run worlds in a shared ROS domain
and Gazebo partition at the same time.

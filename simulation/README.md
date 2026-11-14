# Gazebo simulation

ROS 2 Jazzy uses
[Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/), matching
our original assignment plan. The Dev Container extends Ubuntu 24.04 arm64 with
ROS apt packages; it uses the packaged TurtleBot3 Burger because its differential
drive, LiDAR, wheel odometry, meshes and URDF already support Jazzy/Harmonic.
The current world has a floor and four walls, not a full care-home interior.

## Build and verify

On the Mac, start Docker Desktop and select **Dev Containers: Rebuild and Reopen
in Container** in VS Code. No host ROS, Gazebo or X server installation is needed.
Inside the container, from the repository root:

```bash
bash .devcontainer/setup.sh
bash simulation/verify.sh
bash .devcontainer/verify.sh
```

The first command builds all three packages. The simulation verifier starts a
headless world, checks stable height/orientation, drives forward and stops, and
requires fresh LiDAR, odometry, diagnostic truth, TF and simulation time. It uses
a unique Gazebo transport partition and ROS domain 75, refusing an occupied
domain; set `CAREHOME_TEST_DOMAIN_ID` to another free domain if needed. It stops
its processes and keeps logs under ignored `ros2_ws/log/gazebo-smoke.*`.
The delivery verifier runs the Python suite and independent mock action test.
No colcon package tests are registered yet.

## View and drive

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 launch carehome_simulation simulation.launch.py gui:=true
```

On the Mac, open [the browser desktop](http://localhost:6080/vnc.html?autoconnect=true&resize=scale).
The container starts Xvfb, Fluxbox and noVNC automatically, with port 6080 bound
only to the Mac's loopback interface. Rendering uses Mesa software OpenGL; it may
run slower than real time. `gui:=false` runs only the headless server and bridges.

In another container terminal, source the same setup files and use domain 74:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

The second command stops motion. There is no command watchdog in this minimal
simulation: send zero before leaving a manual drive session. Stop the launch
with Ctrl-C when finished. Do not run multiple worlds in the same ROS domain
and Gazebo partition.

## Data and verification

The [simulation contract](../docs/interfaces.md#simulation-boundary) defines
`/clock`, `/cmd_vel`, `/scan`, `/odom`, `/joint_states` and the TF chain.
`/simulation/ground_truth` is an evaluation diagnostic, separate from robot
localisation. All simulation nodes use simulation time. No SLAM, exploration,
Nav2 server or adaptive scheduling is launched.

Verified in the native arm64 Jazzy Dev Container with Gazebo Sim 8.15.0:
headless motion/stop and sensor checks, and an actual rendered Gazebo GUI through
the Mac browser desktop. Headless checks alone do not verify the GUI.

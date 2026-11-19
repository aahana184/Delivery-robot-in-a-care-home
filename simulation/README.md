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

## Nav2 navigation (first target: reach one room)

`carehome_navigation` adds Nav2 on top of the fresh SLAM launch. SLAM Toolbox
stays the only `map -> odom` source: there is no AMCL and no map server. The
global costmap reads the live `/map`; the planner may plan through unknown space
because the map is partial when navigation starts.

Velocity chain, with the safety layer last:
`controller_server`/`behavior_server` -> `cmd_vel_nav` -> `velocity_smoother`
-> `cmd_vel_smoothed` -> `collision_monitor` -> `/cmd_vel`. The collision monitor
reads raw `/scan` and scales each command so the robot footprint is never less
than 1.2 s from an obstacle along that motion. That brings the robot to a stop
before contact while still letting it turn or back away. Regulated Pure Pursuit
follows the path at up to 0.15 m/s.

An earlier hard-stop circle (0.17 m from the robot's centre) was removed: in one
Room 2 run a wall corner came that close, the circle zeroed every command
including Nav2's spin and back-up recoveries, and the robot stayed frozen until
the 300 s limit. A regression test now rejects stop, slow-down and limit zones.
After the fix all five re-runs passed with no safety stops: Room 2 without RViz
(the frozen case) in 84 s, Room 1 in 55 s, Room 3 in 153 s, Room 2 with RViz in
84 s (0-1 recoveries each), and the blocked-door check below.

From a sourced container terminal, with other simulation launches stopped:

```bash
export ROS_DOMAIN_ID=74
ros2 launch carehome_navigation navigation.launch.py world:=care_home rviz:=true
```

RViz shows the map, both costmaps, the planned path and the red safety-stop
zone. Use **2D Goal Pose** to send a goal by clicking, or in a second terminal:

```bash
ros2 run carehome_navigation navigate_to_room --room room_2
```

Automated check (isolated domain 88, headless, Room 2 by default):

```bash
bash simulation/verify_navigation.sh
ROOM=room_1 bash simulation/verify_navigation.sh
```

It passes only when Nav2 returns `SUCCEEDED` and the simulator's diagnostic pose
is inside the requested room. Logs are under `ros2_ws/log/navigation-check.*`.

Room goals in [`room_goals.json`](../ros2_ws/src/carehome_navigation/config/room_goals.json)
are a **test fixture**: map-frame points worked out from the documented layout and
spawn pose (SLAM's map origin is the start pose). They are not operator-labelled
entrances and must be replaced before real delivery runs. The world bounds in the
same file are evaluation-only and are never sent to Nav2.

Status: **6 of 6 trials passed** on 19 Nov 2026, two per room (Apple Silicon,
8 GB Mac, Docker VM with 4 GB, software rendering, RViz open), each from a fresh
launch at the nurse-station spawn with the current settings:

| Trial | Room | Result | Wall time | Recoveries | NavFn plan failures | "Collision ahead" stops |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | Room 1 | PASS, `SUCCEEDED` | 48 s | 0 | 0 | 0 |
| 2 | Room 2 | PASS, `SUCCEEDED` | 81 s | 0 | 0 | 0 |
| 3 | Room 3 | PASS, `SUCCEEDED` | 149 s | 1 | 0 | 0 |
| 4 | Room 1 | PASS, `SUCCEEDED` | 53 s | 0 | 0 | 0 |
| 5 | Room 2 | PASS, `SUCCEEDED` | 79 s | 2 | 2 | 0 |
| 6 | Room 3 | PASS, `SUCCEEDED` | 140 s | 1 | 1 | 0 |

Every run stopped 0.19-0.20 m from the goal with the diagnostic pose inside the
requested room. No TF extrapolation errors and no failed Nav2 bringups occurred.
NavFn still occasionally logs "Failed to create a plan from potential when a
legal potential was found"; the behaviour tree replans and continues. Two runs per
room is a small sample, and the blocked world is not yet tested.

Tuning learned on this hardware (each fix was prompted by a failed run):

- The global costmap is a 24 m rolling window. Sized to the partial SLAM map it
  rejected Room 2 as `GOAL_OUTSIDE_MAP` (error 204).
- `default_server_timeout` is 500 ms. Nav2's 20 ms default aborted the run when
  the loaded container acknowledged the planner late.
- Turns are limited to 0.4 rad/s (the verified mapping fixture uses 0.25 rad/s).
  At 1 rad/s SLAM smeared the map while the robot turned.
- Inflation uses Nav2's defaults (0.55 m radius, scaling 3.0). With 0.4 m / 4.0,
  plans clipped the nurse-station doorway corner; the controller stopped for
  "collision ahead" up to 61 times per run and some runs never left the room.
- NavFn uses its default Dijkstra search. A* mode produced up to 8 plan failures
  in one run.
- The lifecycle manager starts 6 s after the Nav2 servers. Started together, it
  once timed out asking `bt_navigator` for its state and aborted the bringup.
- Smac 2D was tried as a replacement planner. It got stuck at the same doorway
  under the old inflation, so the planner was not the cause and NavFn was kept.

Known gap: in Jazzy's default behaviour tree a controller `TF_ERROR` is not
recoverable, so a single "extrapolation into the future" TF race (seen once, in a
Smac run) aborts the whole goal. A custom tree that retries it is a possible fix.

Live blockage detection, path-cost queries for the task manager, and the
task-manager connection are next.

### Blocked-door safety check

In `care_home_blocked` the static trolley covers Room 2's doorway. The check sends
the robot to Room 2, cancels after 180 s as the task manager would, then sends it
to Room 1. It passes only if the robot never touches the trolley, never gets
inside Room 2, and still reaches Room 1. Trolley clearance is measured from the
simulator pose and the trolley footprint in `room_goals.json`, both evaluation-only.

```bash
bash simulation/verify_blocked_door.sh
RVIZ=true bash simulation/verify_blocked_door.sh
```

Results on 19 Nov 2026 (same Mac and container as above), both **PASS**:

| Measure | With old stop circle | After safety fix |
| --- | --- | --- |
| Closest robot footprint came to the trolley | 0.20 m (no contact) | 0.28 m (no contact) |
| Robot inside Room 2 | never | never |
| Nav2 gave up on Room 2 by itself | no; cancelled at 180 s, 5 recoveries | no; cancelled at 180 s, 1 recovery |
| Room 1 afterwards | `SUCCEEDED` in 14 s, inside Room 1 | `SUCCEEDED` in 17 s, inside Room 1 |
| Collision monitor actions | none | none |

An earlier 420 s run gave the same safety result (0.25 m closest, never inside
Room 2) and showed that **Nav2 does not give up on a blocked room here**. Because
the planner may plan through unknown space, it kept finding routes into Room 2
through parts of the building it had not mapped yet: into Room 3, along the far
end of the corridor and around the outside walls, with the planned route growing
up to 25 m. Consequences:

- A blockage detector cannot wait for Nav2 to fail. It has to recognise lack of
  progress toward the destination (for example distance remaining not
  shrinking, or the route growing far beyond the original one) and report
  `BLOCKED` so the task manager can cancel and postpone.
- The fixed-order baseline needs its own time or attempt budget; "Nav2 retries"
  alone never ends in this world.
- After exploration has mapped the building, planning through unknown space could
  be switched off for deliveries; Nav2 would then fail quickly with no valid path.
  That needs agreeing with the exploration and mission-controller work.

The collision monitor published no actions in either blocked-door run: the planner
kept the robot at least 0.20 m from the trolley. (These runs still had the old
0.17 m stop circle; the approach zone is unchanged.) Testing the safety layer
against an obstacle that appears in front of a moving robot is part of the
temporary-obstacle scenarios.

## Live blockage detection

`blockage_detector` (package `carehome_navigation`) gives the task manager the
`BLOCKED` / `PROGRESS` / `UNKNOWN` evidence its adaptive policy expects on
`delivery/blockage`. It listens only to the task manager's own topics:
`delivery/ownership` (run, grant, clock origin), `delivery/status` (which
attempt is `ACTIVE` and to which room) and the `navigation_feedback` events on
`delivery/events` (Nav2 distance remaining and robot pose). It publishes about
once a second, with run-clock timestamps and a 3 s `valid_until` refreshed each
second so continuous evidence stays continuous.

It does not wait for Nav2 to fail, because in the blocked-door tests Nav2 never
gave up by itself. For the active attempt it reports:

| Status | When |
| --- | --- |
| `PROGRESS` | In the last 30 s the robot reached a new best (by 0.25 m) in **either** Nav2's route distance or its straight-line distance to the room |
| `BLOCKED` | No new best in either for 30 s; **or** it got within 2.5 m of the room and then moved 1.5 m further away (reached the doorway and turned back); **or** the route grew to 1.6x and 3 m beyond the first one |
| `UNKNOWN` | No feedback for 5 s, or no distance estimate yet |

Both distances are needed. On a map that is still being built the route grows
as walls appear, which gave false stalls in replayed Room 3 runs, while a detour
through unmapped space makes the route shrink as the robot drives it. The task
manager decides what to do: after 20 s of continuous `BLOCKED` it cancels and
postpones the request. Room poses for the straight-line measure come from the
same `carehome_destinations.json` the task manager navigates to (a test fixture
like `room_goals.json`).

`delivery_navigation.launch.py` runs the whole stack: Gazebo, SLAM, Nav2, the
task manager (adaptive policy, `result_timeout_s` 300) and the detector. The end-to-end check stands in for
the mission controller (it grants DELIVERY readiness) and the request sender:

```bash
bash simulation/verify_delivery_blockage.sh                  # trolley blocks urgent Room 2
SCENARIO=clear bash simulation/verify_delivery_blockage.sh   # no trolley: false-alarm check
RVIZ=true bash simulation/verify_delivery_blockage.sh
```

Results on 19 Nov 2026 with the final settings (same Mac and container as above):

**Blocked door: PASS.** An urgent Room 2 request (trolley across its door) and
a normal Room 1 request:

| Run time | Event |
| --- | --- |
| 12 s | Room 2 dispatched first (priority 3) |
| 109 s | Detector `BLOCKED`: "reached 1.86 m from the destination, now 3.39 m away" |
| 129 s | 20 s grace over: Room 2 cancelled (`persistent_blockage`) and postponed; Room 1 dispatched |
| 139 s | Room 1 delivered, robot inside Room 1 |
| 149-210 s | Room 2 retried, `BLOCKED` after 31 s with no progress, postponed again |
| 230-312 s | Third attempt; the 300 s request timeout fails it with a staff alert |

There were no `BLOCKED` reports on the Room 1 attempt. The closest the robot
came to the trolley was 0.24 m, and it never entered Room 2.

**Clear building: PASS.** Rooms 3, 2 and 1 were all delivered, each with the
robot inside the room. There were **0** `BLOCKED` reports in 251 observations and no
blockage registered by the task manager. This run used `request_timeout_s:=900`
because its three requests are served one after another.

Known gaps:

- On the third Room 2 attempt the robot never came within 2.5 m of the door. Nav2's detour
  route kept shrinking, so the detector reported `PROGRESS` for about 80 s and the request
  timeout ended it rather than the detector. Remembering how close previous
  attempts at the same room got would close this.
- Thresholds (30 s, 2.5 m, 1.5 m, 1.6x + 3 m) are tuned to this layout and Nav2
  setup from replays of 26 recorded Gazebo traces (6 kept as unit-test
  fixtures) and these two runs, and need agreeing with the
  scenario and experiment work. A short `BLOCKED` during Nav2's own recoveries
  is expected and harmless below the 20 s policy grace.
- The detector only sees progress. It cannot tell a person from a trolley, and it does
  not use the laser scan directly.

Fixes found while building this, now in the launch and test scripts:

- **Nav2 bringup.** Nav2's lifecycle manager allows a node about 2 s to answer
  and aborts the whole bringup otherwise. With the full stack running,
  bt_navigator kept missing that. `nav2_bringup` now starts Nav2 once every node
  answers, with retries (`autostart: false`).
- **Launch settings.** `navigation.launch.py` resolves its settings at launch
  time. Its delayed Nav2 start failed ("launch configuration 'nav2_delay_s' does
  not exist") when another launch file included it in a scoped group.
- **Shared memory.** Force-stopped runs filled the container's 64 MB
  `/dev/shm` with Fast DDS segments until nodes stopped discovering each other.
  The test runner now runs `fastdds shm clean` before and after each run.
- **Result timeout.** A 120 s navigation result timeout raised false staff alerts
  on the ~135 s Room 3 trip, so the delivery launch uses 300 s.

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

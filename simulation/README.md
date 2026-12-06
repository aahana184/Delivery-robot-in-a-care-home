# Gazebo simulation

ROS 2 Jazzy uses [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/).
The simulated robot is the custom delivery robot from the project proposal
(see [Robot](#robot)). The packaged TurtleBot3 Burger that stood in for it
earlier is still selectable. All geometry is local.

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

## Robot

| | Custom delivery robot (default) | TurtleBot3 Burger (option) |
| --- | --- | --- |
| Name | `carehome_delivery_robot` | `turtlebot3_burger` |
| Body | 0.60 × 0.50 m, 1.10 m tall | about 0.14 × 0.18 m, 0.19 m tall |
| Drive | differential, wheels on the centre line (0.44 m apart, 0.08 m radius), four casters | differential, rear caster |
| Turning circle | 0.39 m radius about its centre | 0.11 m |
| Sensors | 360° LiDAR at 0.25 m with an 8 m range, wheel odometry, IMU | 360° LiDAR at 0.18 m with a 3.5 m range, wheel odometry, IMU |
| Nav2 shape | rectangle footprint, 0.70 m inflation | 0.11 m circle, 0.55 m inflation |

The custom robot carries one compartment per resident room and a locked
medication compartment. They are visual only: compartment control is outside the
project scope. It publishes and subscribes on the same topics and frames as the
Burger (`/cmd_vel`, `/scan`, `/odom`, `/tf`, `/joint_states`; `odom`,
`base_footprint`, `base_link`, `base_scan`), so SLAM, the bridge and the task
manager are unchanged.

Every launch file takes `robot:=`; the default comes from
`carehome_simulation/config/robots.json`, which is the one list of robots and
their dimensions. The environment variable `CAREHOME_ROBOT` changes the default
for launch files and check scripts together:

```bash
ros2 launch carehome_navigation navigation.launch.py world:=care_home                          # custom robot
ros2 launch carehome_navigation navigation.launch.py world:=care_home robot:=turtlebot3_burger # earlier robot
ROBOT=turtlebot3_burger bash simulation/verify_navigation.sh                                    # check scripts
```

How the choice is applied:

- **Gazebo.** The world files name one robot. The launch runs a copy of the
  world with the selected robot in the `carehome_robot` include
  (`carehome_simulation/robots.py`); the instance name, spawn position and the
  ground-truth pose plugin are unchanged.
- **Model.** `models/carehome_delivery_robot/model.sdf` is the Gazebo model and
  `urdf/carehome_delivery_robot.urdf` the description for robot_state_publisher
  and RViz. `tests/test_robot_model.py` checks that the two agree with each
  other and with `robots.json`.
- **LiDAR.** It sits in a slot between the drive base and the cabinet, on the
  turning centre. The robot's own visuals carry a visibility flag the LiDAR
  ignores, so the four slim posts of the slot do not appear in the scan. This
  is a simulation simplification: a real robot would lose a few degrees behind
  each post.
- **Nav2.** `carehome_navigation/config/nav2_params.yaml` holds the shared
  settings. `config/robots/carehome_delivery_robot.yaml` holds only what
  differs (rectangle footprint, 0.70 m inflation, gentler accelerations); the
  launch merges the two (`carehome_navigation/robot_params.py`). Cruise speed
  (0.15 m/s) and turn rate (0.4 rad/s) are the same for both robots.
- **Evaluation.** The blocked-door and delivery checks measure the gap to the
  trolley with the robot's real body shape and heading, not a circle.

- **Evaluation.** The blocked-door and delivery checks read which robot is
  simulated from the running robot description, so they follow `robot:=` too;
  `--robot` on a check only asserts what it should find.
- **Own parameter files.** A command that passes `params_file:=` should also pass
  `robot:=`: the file decides Nav2's footprint, the robot argument decides what
  is simulated, and nothing reconciles the two.

### Exploration with the custom robot

Since 5 December 2026, `mission.launch.py` and `label_destination` default to the
custom robot, like every other launch (`mission_default_robot` in `robots.json`).
They do not follow `CAREHOME_ROBOT`; `robot:=turtlebot3_burger` (or
`--robot turtlebot3_burger`) selects the TurtleBot. Exploration protects the
robot with a disc about its centre: 0.22 m for the Burger and 0.42 m for the
custom robot, which needs that to cover its corners when it turns. The radius is
one value per robot (`exploration_clearance_m`) that reaches the authority node,
the Transition controller and the mission node from `robots.json`.

**Lidar range.** The custom robot's lidar reaches 8 m; the TurtleBot's reaches
3.5 m. SLAM Toolbox's `max_laser_range` follows the selected robot:
`config/slam.yaml` keeps the shared settings with 3.5 m, and
`config/slam_robots/carehome_delivery_robot.yaml` overrides only that one value
with 8.0. `mapping.launch.py` merges the two (`carehome_simulation/slam_params.py`)
and starts SLAM with the merged file; `mission.launch.py` reads the same merged
settings. The SLAM limit must equal the sensor's real maximum, because
no-return rays clear free space up to it; `robots.json` lists the value as
`lidar_max_range_m` and `tests/test_slam_params.py` checks that the model, the
robot list and the merged SLAM settings agree. Scan count, rate, minimum range,
resolution and noise are unchanged, and so are the Nav2 costmap ranges
(2.4–3.0 m), every clearance and every safety check. The three missions below
were recorded before this change; run 3 tested the same 8 m range.

**Status on 5 December 2026.** One recorded custom-robot mission handed over and
delivered all three rooms (1–2 December, older code; see
[experiments/README.md](../experiments/README.md#recorded-end-to-end-missions)).
Three missions on 5 December in world `care_home` did not hand over. Runs 1 and 2
used commit e388212 as committed; run 3 used the same commit with a test-only
8 m lidar range. In each, a scripted stand-in for the operator gave the room labels through
the real `label_destination` tool, which only accepts a label that is valid in the
live map, at the fixture room poses; the mission then decided for itself.

| Run | Lidar range | Outcome | Labels accepted | Exploration goals (succeeded / failed) | Why no handover |
| --- | --- | --- | --- | --- | --- |
| 1 | 3.5 m | TIMEOUT at 1200 s | all three, within 4 min | 9 / 17 | For 16 minutes readiness said `room_2 has no current dual-grid route`. |
| 2 | 3.5 m | PARTIAL at 741 s | all three | 8 / 29 | Exploration stopped with 383 frontier cells left ("residual frontiers blocked, unchanged or attempt budgets exhausted"); Room 3's stopping disk was never seen clear in both grids. Room 2 and Room 3 interiors were only 36% and 25% mapped. |
| 3 | 8 m (test only, not committed) | PARTIAL at 546 s | Rooms 1 and 2 | 10 / 9 | Rooms 1 and 2 were 68–76% mapped with full-width doors, but exploration stopped with 570 frontier cells left ("finite candidate preflight work budget exhausted") after 219 candidate goals were rejected for path clearance; Room 3 was 8% mapped. |

Two limits explain this:

- **Doorway route margin.** Readiness needs a 0.445 m disc (0.42 m clearance plus
  half a cell) to fit along the whole route in both the SLAM map and the
  costmap. In a 1.20 m door that leaves 0.31 m of slack, so about 0.1 m of map
  smear on each door jamb is enough to fail it. With a 3.5 m lidar the robot sees
  almost no along-corridor wall in front of Room 2 (the corridor ends are 6 m
  away), SLAM's position along the corridor drifts there, and Room 2's doorway was
  drawn 19–20 free cells wide against 21–22 for the other rooms. The 8 m test run
  drew all mapped doors at full width.
- **Exploration path clearance.** Exploration checks each candidate path with a
  0.52 m disc (clearance plus the 0.1 m tracking allowance), which leaves a 0.16 m
  lane in a 1.20 m door. Most candidate paths into the rooms fail this, and the
  finite preflight work budget (`work_limit` in `exploration.py`) runs out before
  every room is observed.

Lowering the clearance, the tracking allowance or the half-cell term would weaken
the any-heading safety guarantee, so none of them was changed. The 8 m lidar
alone was not enough (run 3 still ended PARTIAL). With the 8 m lidar and
corridor first together, all four fresh missions handed over and delivered (see
the results after the next paragraph). The paired delivery experiments
do not explore (they use the custom robot with fixture room coordinates), but
they do build a fresh SLAM map, so the 8 m lidar changes their maps and
costmaps: see [experiments/README.md](../experiments/README.md#reproducibility).

**Corridor first (added after these runs).**
In run 3 the robot drove into Room 2 because a goal there was the nearest, and
afterwards no exit path passed the path check. Exploration now tries the goals
it can reach without passing a gap narrower than the stopping disc (clearance
plus the 0.2 m stop tolerance: 0.62 m for the custom robot) before the others.
For the custom robot those are the corridor goals; goals inside the 1.2 m-door
rooms are marked `narrow` and held back while a corridor goal can still be
tried. The hold ends once each corridor goal has been tried with no map change
near it since, or its pose or 0.5 m region has used its 3 attempts; a cooldown
does not end it. Once it has ended, room goals rank on attempts and path length
like any other goal, so a corridor goal that keeps reappearing at a new pose in
a used-up region cannot keep them waiting. Each frontier with no corridor-side stand-off also gets a
`look_in` goal: the nearest corridor-side stopping position, facing the frontier,
so the room is observed through its door (at most six per survey, 0.5 m apart).
Look-ins are ordinary stand-offs in the same stopping-disc and route sets, and
preflight and every path check are unchanged. On the run 3 grids, from the
corridor, this gives 32 corridor goals, 64 room goals and look-ins at all three
room doors; 4-connected lattice paths to the look-ins pass the unchanged
`validate_planning_path` check (`tests/test_corridor_first.py`). This is a
per-robot setting, `exploration_corridor_first` in `robots.json`: on for the
custom robot, off for the TurtleBot, whose exploration is exactly as before.
While room goals are held for a corridor goal that is cooling down, exploration
waits without running down its 15 s "nothing left to try" window, so the room
goals still get their full chance once the hold ends.

**Result with both changes (5 December 2026, commit 18b29dd).** Four fresh
custom-robot missions in world `care_home`, each with the same scripted stand-in
for the operator's labels and the S1 requests, all handed over and delivered:

| Mission | Delivery granted (s after launch) | Labels accepted | Delivered | Exploration goals (succeeded / failed) |
| --- | --- | --- | --- | --- |
| 1 | 249 | all three | 3/3 | 12 / 9 |
| 2 | 244 | all three | 3/3 | 11 / 12 |
| 3 | 264 | all three | 3/3 | 10 / 13 |
| 4 | 327 | all three | 3/3 | 14 / 7 |

In mission 3, whose true path was recorded every second, the robot explored only
from the corridor and the nurse station and entered the rooms only to deliver.
Earlier the same day, without these changes, none of three missions handed over.
Handover is earlier than in the 1–2 December run (657 s) because the rooms are
seen from their doors; unexplored corners remain, as the readiness rule allows.
This is four runs in one world with scripted labels: a success rate, not a
guarantee. The timer fix described above came after these four runs; two more
missions on the final commit c47f156, which includes it, also handed over (at 285 s
and 239 s) and delivered 3/3, so six of six in all. On the same code a TurtleBot
mission still handed over and delivered 3/3, and the paired delivery runs S1, S2,
S3, S4 and S7 (seed 1, custom robot) all completed with every delivery inside its
room. The six missions were development runs with scripted labels, RViz off and no
ROS bag. The five official missions on the tag (6 December), with RViz, a 30-topic
bag, screen capture and labels chosen from the live map by an AI agent operator
(missions 02-05; mission_01 got none), gave 2 of 5: see the
[final mission evidence](../experiments/final_missions/2026-12-06-nur/README.md)
and the [diagnostic runs](../experiments/diagnostics/2026-12-06/README.md).

The rest of this section is the earlier history.

At the 1 December checkpoint, with `robot:=carehome_delivery_robot` exploration did not work yet. Two trials
on 1 December 2026 both ended `PARTIAL` about 17 s after `EXPLORING` began,
before any Nav2 goal was sent and without the robot moving: no frontier had an
admissible stand-off goal. Widening the stand-off distance from 0.8 m to 1.1 m
made no difference, so that change was not kept. The cause was not diagnosed
further. Even with goals, the arithmetic is tight: a 0.42 m disc plus the 0.1 m
tracking allowance leaves a 0.16 m lane in a 1.2 m room door, against 0.56 m
for the Burger. At that checkpoint, exploration with the larger body was open work.

The bounded subcell fallback addresses a subsequently recorded startup sampling
case: no 0.62 m cell-centred endpoint survived, while an off-cell endpoint passed
the same exact grid and native checks. It keeps all cell-centred choices when
available, samples at most 32 cells × 24 offsets otherwise, and preserves the
0.42/0.52/0.62 m execution/planning/stopping requirements. Nearby sensing goals
must request a meaningful new heading; unchanged successful sensing is deferred.
The bounded live check on 1 December remained safely stationary and ended
`PARTIAL` with 695 frontier cells and zero navigation attempts. Its different
initial scan/map left no continuous 0.62 m endpoint: the maximum cell-centre
SLAM clearance was 0.5668 m, and even the half-cell diagonal upper bound was
0.6022 m. This is retained as a negative regression; the earlier snapshot is
only an offline positive. Controller execution, stopping and mapping gain from
refinement remain unverified, so no full mission followed. Evidence is under
`simulation/outputs/subcell-refinement-2026-12-01/` (local, not included by Git).

Follow-up (1 December, `outputs/subcell-refinement-2026-12-01/observability/`):
the pinned SLAM startup-evidence patch admits a finite `startup_scan_count: 3`
batch while stationary, then retains the existing 0.1 m / 0.1 rad motion gates.
The wrapper owns the unchanged 0.2 s cadence; the redundant native 3600 s gate
and floating-point duplicate time comparison no longer discard the batch.
Occupancy confidence, unknown handling, robot geometry and Nav2 settings remain
unchanged. `.devcontainer/setup.sh` builds both pinned patches in a separate,
patch-keyed source cache, preserving earlier caches. No sensing manoeuvre is needed.

Three fresh Gazebo initialisations gained 20.055, 15.265 and 18.850 m² known free
area and stopped safely. First-goal results were success, endpoint-invalidation
abort after rotation, success. One subsequent fixed-config mission reached
`READY_FOR_DELIVERY_WITH_RESIDUALS` at ROS 365.542 s with 356 frontiers and
17.3625 m² unknown; this is **not COMPLETE**. All room labels were manual; one
initial corridor label was corrected before handover, with the original retained.
The matching exploration cancellation result (364.574 s) preceded delivery grant
(366.158 s). Room 1 returned Nav2 success and `DELIVERED` at 398.476 s; offline
truth confirms physical room entry. Final target error was **0.20209 m**, outside
the unchanged 0.20 m point tolerance. This is an operational room-delivery demo,
not a passing strict physical point-arrival check or a reliability guarantee.
Final regressions: 428 run, 419 passed, nine existing opt-in skips. Local MCAPs,
source/config identities, manual-input records and audits are retained; they are
not automatically available through GitHub. Historical SLAM obstacle persistence
remains a separate unresolved reliability issue.

### Checks run with the custom robot

One run each on 1 December 2026, in the Dev Container (software rendering),
after the last code change. These show the robot works; they are not a
reliability measurement.

| Check | Command | Result |
| --- | --- | --- |
| Simulation smoke | `bash simulation/verify.sh` | passed |
| Layout, both worlds | `python3 simulation/check_care_home.py` | passed: LiDAR matched the geometry on at least 99% of rays at every pose; drove through each open doorway and turned 90° inside each room; stopped with its front face on the wall, bed and trolley with no creep |
| Mapping | `python3 simulation/verify_mapping.py` | passed: drove the nurse-station exit, corridor and Room 2 entry while SLAM built the map; known map grew from 3.9 m² to 57.4 m²; a fresh restart started from an empty map |
| Room 1 | `ROOM=room_1 bash simulation/verify_navigation.sh` | reached in 38.5 s, 0 recoveries |
| Room 2 | `bash simulation/verify_navigation.sh` | reached in 60.5 s, 2 recoveries |
| Room 3 | `ROOM=room_3 bash simulation/verify_navigation.sh` | reached in 102.0 s, 2 recoveries |
| Blocked door | `bash simulation/verify_blocked_door.sh` | passed: never entered Room 2, body never closer than 0.43 m to the trolley, then reached Room 1 in 64.6 s |
| Delivery, blocked | `bash simulation/verify_delivery_blockage.sh` | passed in 313 s: Room 2 postponed twice for persistent blockage, Room 1 delivered, staff alert at the request timeout; never closer than 0.54 m to the trolley |
| Delivery, clear | `SCENARIO=clear bash simulation/verify_delivery_blockage.sh` | passed in 230 s: Rooms 3, 2, 1 delivered, no BLOCKED observation |

Earlier runs the same day, before the review fixes, gave Room 1 38 s, Room 2
60 s, Room 3 103 s and 123 s (2 and 6 recoveries), blocked door 0.37 m, and the
clear delivery 233 s.

What these runs also show:

- **Room 3 ends off target.** Nav2 reported success each time, with the robot
  inside the room, but by simulator ground truth it stopped 0.30 to 0.40 m from
  the Room 3 goal (0.17 m and 0.19 m in Rooms 1 and 2). That is SLAM drift along
  the corridor, the same effect the localisation evaluation measured with the
  Burger, and it is not specific to this robot.
- **The safety layer was not seen stepping in.** The collision monitor reported
  no action in any run, as with the Burger.
- **Known detector gap unchanged.** A third attempt at a blocked room that
  follows a long detour can still look like progress for a while.

The TurtleBot was re-checked after the change: Room 2 reached, layout check
passed, blocked-door check passed when selected with `robot:=turtlebot3_burger`
(the check read the robot from the simulation), and four minutes of
`mission.launch.py` explored as before (11.9 m travelled, corridor and Room 1
entered, 9 Nav2 goals succeeded and 15 failed, no clearance mismatch).

One practical limit of the software-rendered container: starting the full
delivery stack with `gui:=true` left Nav2 unable to come up in one attempt
(the lifecycle bringup timed out under the extra rendering load). Starting
headless and opening the window afterwards with `gz sim -g` on the same
`GZ_PARTITION` worked each time.

Unit tests: 414, all passing in the container (9 opt-in skips), including
`RUN_NAV2_OWNERSHIP_INTEGRATION=1 python3 -m unittest tests.test_managed_goal_routing`.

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

RViz shows the map, both costmaps, the planned path and the red approach
footprint. The default RViz **2D Goal Pose** tool publishes `/goal_pose`; Nav2's
built-in relay turns those clicks into navigation actions in this standalone
launch. Managed mission/delivery launches disable that route so room labels
cannot preempt the owner. An explicit standalone action client is also available:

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

### Removed obstacles and the doorway look-first option

**The problem.** When an obstacle is removed (scenario S3 removes the Room 2 doorway
trolley 180 s after delivery starts), the robot can keep treating the doorway as
blocked:

- SLAM keeps it. Karto marks a cell occupied while more than 10% of all rays that
  ever reached it ended there (`occupancy_threshold` 0.1, over every scan since
  launch). A trolley watched for three minutes needs roughly eight times as many
  clear rays afterwards before its cells turn free.
- The global costmap re-copies `/map` every second. Live LiDAR rays only override it
  for the cells they cross in that update (`LiveObstacleLayer`, clearing range
  2.4 m), so the doorway shows open only while the robot is close and looking at it.
- A retry that starts inside another room cannot see the doorway. NavFn plans a long
  detour through unknown space and the blockage detector correctly reports no
  progress.

Measured on 1–2 December 2026 (custom robot, S3 with the adaptive controller, Aahana's
sender from PR #13): in three runs Room 2 was never delivered after the trolley was
removed (`attempt_budget_exhausted`). Map snapshots of the doorway showed 69–71 SLAM
cells still occupied two to three minutes after the removal.

**The option.** `doorway_look_first:=true` (`navigation.launch.py` and
`delivery_navigation.launch.py`, off by default) gives NavigateToPose
`config/behavior_trees/doorway_look_first.xml`:

- for a goal at one of the three fixture rooms, the robot first drives to a corridor
  point about 1 m in front of that room's door (map x 3.4), waits 2 s, then runs the
  stock Nav2 tree into the room;
- from there the doorway is inside the clearing range, so fresh rays overwrite the
  stale cells while the planner chooses the route;
- it is skipped for other goals and when the robot is already within 2.6 m of the goal;
- a failed look leg never aborts the goal.

Nothing else changes: costmap layers, SLAM, the collision monitor and exploration are
untouched, and `mission.launch.py` does not use the option. It only recognises the
fixture room positions, so it does not help in the mission flow, where rooms are
labelled by hand.

```bash
EXTRA_LAUNCH_ARGS="doorway_look_first:=true" bash simulation/verify_delivery_blockage.sh
EXTRA_LAUNCH_ARGS="doorway_look_first:=true" SCENARIO=clear bash simulation/verify_delivery_blockage.sh
ros2 launch carehome_navigation delivery_navigation.launch.py world:=care_home_blocked doorway_look_first:=true
```

Results with the custom robot, 1–2 December 2026. S3 runs used a local branch with PR #13 on top of main; the tree was the same file.

| Check | Without the option | With `doorway_look_first:=true` |
| --- | --- | --- |
| S3, Room 2 after the trolley is removed | failed in 3 of 3 runs | delivered in 3 of 3 runs, on the second attempt (245, 256 and 301 s) |
| Permanent trolley (`verify_delivery_blockage.sh`) | passed | passed three times: Room 2 FAILED and never entered, closest 0.36–0.37 m, Room 1 delivered |
| Clear three-room delivery (`SCENARIO=clear`) | passed (230–242 s) | passed three times (250, 252 and 270 s); one run had a single short BLOCKED observation, below the check's 10 s limit |

An earlier version without the "already within 2.6 m" check made the robot back out
of Room 1 to look at its door; the detector flagged that as a retreat for 6 s and the
permanent-trolley check failed. The check above fixed it.

**Not fixed here: the stale SLAM map itself.** That belongs to the SLAM settings. In a
local trial, `occupancy_threshold: 0.35` in `slam.yaml` (default 0.1) cleared the old
trolley face from `/map` within one corridor pass (5–6 occupied cells left, the real
door jambs). Room 2 was delivered in 2 of 2 S3 runs, on the last allowed attempt, and
the permanent-trolley, blocked-door and mapping checks still passed. It changes how
every map is built, so it is not part of this change and needs the SLAM owner's
review; it is two runs only.

## Layout and clearance

| Space | Clear dimensions / arrangement |
| --- | --- |
| Main corridor | 2.4 m wide, 12 m long, north–south |
| Resident rooms | East side; at least 3.6 × 3.85 m each |
| Resident doorways | 1.2 m clear width; centres at y = -4, 0, 4 for Rooms 1, 2, 3 |
| Nurse station | Southwest; 3.6 × 5.925 m, 1.6 m entrance; blue counter/zone |
| Kitchen/loading | Northwest; 3.6 × 5.925 m, 1.6 m entrance; tan counter/zone |

The custom robot's body is 0.60 × 0.50 m: a centred passage through a 1.2 m
resident doorway leaves 0.35 m on each side, and its 0.39 m turning circle
clears the jambs by 0.21 m. The Burger's collision envelope is approximately
0.14 × 0.178 m (about 0.51 m each side); the original layout checks use a
0.4 m swept diameter, and `tests/test_robot_model.py` repeats them with the
custom robot's turning circle. Beds leave at least 2.35 m between their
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
launch adds SLAM/RViz only. The separate mission launch below adds exploration,
Nav2 and delivery scheduling.
Manual driving uses `/cmd_vel`; send zero before leaving a session because the
minimal robot has no command watchdog. Do not run worlds in a shared ROS domain
and Gazebo partition at the same time.


## Autonomous mission

`READY_FOR_DELIVERY_WITH_RESIDUALS` means the three observed, manually labelled
current-session destinations have validated known-free routes and stopping
clearance, with current healthy sensors and coherent scan-time localisation.
Exploration starts from a fresh sensor map; unknown is never traversable. The
matching terminal exploration result must release the slot before delivery owns
navigation. Remaining unknown area and frontier count are logged explicitly;
useful exploration may remain and this outcome does not mean COMPLETE.

This is a project design decision of 30 November 2026, not explicit lecturer approval.
The earlier pilot's global plateau, exhaustive residual bound, 60 s cumulative
correction/grid-phase window and successful-stop count have been removed from
this barrier. The obsolete `readiness_plateau_s`, `readiness_growth_m2`,
`readiness_information_m2` and `readiness_correction_*` launch arguments are removed.
Current health/consistency, 0.22 m execution checks, 0.42 m destination stopping disks,
planning/controller protection and all attempt/time limits remain unchanged.
Historical pilot outcomes, including MISSION_READY_WITH_RESIDUALS proposals and
recorded TIMEOUT/PARTIAL/FAILED runs, are preserved below without relabelling.
The 2 m loop-search window remains a candidate, not generally validated.

One prospective run of this revised policy completed on 30 November 2026:
`outputs/operational-handover-2026-11-30/fresh-mission-1/`. All three labels were
manual, entered only after observed interior patches were visible (ROS 207.160,
254.008 and 461.036 s). Exploration had 19 Nav2 successes and 14 aborts; its last
matching success was at 477.662 s. Readiness at 478.456 s explicitly retained
302 frontier cells and 36.6175 m² unknown in the map extent; useful unexplored
space remains. Ownership was granted at 479.566 s. The single Room 1 request
reached matching Nav2 success and DELIVERED at 558.300 s. Offline ground truth,
aligned once at startup 8 s, placed the robot 0.15135 m from the labelled target
(configured tolerance 0.20 m). This demonstrates operational handover and delivery,
not exhaustive mapping or general reliability. Fourteen planning/guard rejections
were preserved; no accepted transition exceeded its bound. The stopped MCAP,
`offline-mission-audit.json`, `offline-alignment.json`, manual-input records and
frozen source/configuration retain the evidence. Launch, recorder and observers
exited 0; no automatic repeat ran. Previous failed outcomes remain unchanged.

Retrospective evidence in `outputs/residual-readiness-2026-11-27/` leaves
`fresh-dual-1`'s TIMEOUT at 1216.672 s unchanged. No labels were configured, so
the full proposed rule never fires. A scalar 60 s area plateau already occurs
at 864.4 s while large unknown areas remain; it is insufficient. The final
92 frontiers border 11.388 m² of potentially informative unknown, including
extent-connected regions; total unknown is 12.965 m². Manual labels alone do
not certify these residuals insignificant. This conservative implementation
may refuse operational readiness until more informative sensor evidence exists.

One fresh recorded trial (`fresh-residual-1`) ended **FAILED at 827.808 s**:
the unchanged 0.22 m map/TF footprint failed its five-second reconciliation.
There were 89 terminal Nav2 goals (54 succeeded, 35 aborted), 334 residual
frontiers and 25.230 m² unknown. Manual room_2/room_3 labels were accepted;
the room_1 entrance-label attempt occurred after shutdown and was not saved.
No operational readiness, delivery grant or delivery occurred. The stopped bag
passed integrity, required-topic, late-sensor and sequence checks; all test
processes stopped. The final estimated footprint intersects one occupied SLAM
cell; its physical-versus-mapping cause remains unconfirmed. Focused Jazzy tests:
56 passed. Full suite: 264 passed, three unrelated opt-ins skipped; colcon still
registers zero tests. This is a failed live trial, not an exploration-to-delivery
demonstration. Exact traces, manual inputs and commands are retained with it.

The focused footprint diagnosis is in `outputs/footprint-failure-2026-11-27/`.
The first occupied-cell intersection occurs between 821.020 and 821.040 s;
the guard rejects it at 821.040 s. Grid content and map→odom were unchanged
during this crossing. A 1.58 mm path-tracking deviation consumed the accepted
path's 1.03 mm margin to that cell; stop latency added further motion. Offline
physical geometry places the robot centre at least 0.2915 m from the bed,
so this is not evidence of contact. Circle/cell geometry and timestamps were
cross-checked; the occupied cell is still a valid reason to stop.

A specific scan-admission defect was reproduced: SLAM's default distance-only
wrapper rejected pure rotations before applying `minimum_travel_heading`.
`check_min_dist_and_heading_precisely: true` now honours both configured
0.1 m/0.1 rad thresholds. Translation-only admission becomes slightly stricter
(0.1 m versus the prior effective 0.0894 m); no threshold was lowered. A real-SLAM
recorded-input regression fails before this setting and passes after it. Short
real sensing accepted seven mapping poses versus one before. A subsequent real
corner goal aborted on path-connection clearance with the 0.22 m footprint still
clear. This does not demonstrate resolution of the original historical cell or
successful mission handover. Controller/guard/readiness logic remain unchanged;
no full mission was run for this diagnosis.

The subsequent focused corner check adds `tracking_allowance_m:=0.1` to
exploration route selection and returned-plan admission in **both** current
grids. Execution still requires 0.22 m; endpoint clearance remains 0.42 m
(the tracking reserve is inside the 0.20 m stopping tolerance). The unchanged
guard implementation validates each new plan before `FollowPath` receives it,
and continues validating execution independently. NavFn and delivery settings
are unchanged: this filters tight paths, rather than generating wider ones.
Replanning also requires the reserve at the current pose/connection and may
conservatively stop while the execution footprint remains safe. The configurable
0.10 m default is a development choice, not a guaranteed tracking-error bound.
Geometry tests preserve 1.20/0.70/0.65 m openings and reject a 0.45 m opening
without sufficient reserve; these are not physical doorway traversal results.

In `outputs/tracking-allowance-2026-11-27/`, a real controller-input test admitted
a nominally clear 0.22395 m polyline, then stopped on footprint clearance after
10.63 mm tracking deviation. The SLAM/master hashes and map→odom remained fixed
at the crossing. This supplied test path is **not NavFn output** or a recreation
of the original SLAM state. The final helper repeated the footprint stop with
4.31 mm deviation and confirmed its new controller UUID reached CANCELED.
Three fresh native NavFn corner goals
succeeded with the reserve, no guard rejection and minimum reconstructed
20 ms sampled clearance of 0.3819 m. A tight supplied path was denied by the
planning check before controller submission; an explicitly unsafe supplied
path was denied by the original execution guard with no planning reserve.
No full exploration mission, room labelling, handover or delivery was run.
Readiness/completion rules and the separately tested scan-admission fix remain
unchanged. Setup/discovery failures are retained alongside successful checks.
The corrected helper initializes guard subscriptions before path preparation,
without ticking an empty path or extending its total probe budget. A prior cold
control failed before controller submission; its missing guard audit and a
SLAM abort during teardown remain recorded, not reclassified as tracking proof.
Focused affected tests: 98 passed; separate recorded-input scan-admission test:
one passed. Neither selected run skipped tests; colcon still registers zero.

Repeat only these short diagnostics inside the sourced container. They use an
isolated physical corner arena, unchanged Burger, live scans/SLAM, a manually
specified test-goal region and domain 97 (which must be free). No geometry or
ground truth enters navigation. Fresh output names are mandatory; the helper
builds its native diagnostic and stops all its processes. Controlled paths and
their expected rejections are labelled separately from native navigation.

```bash
python3 simulation/verify_corner_tracking.py --name corner-safe-new
python3 simulation/verify_corner_tracking.py --name corner-tight-denied-new --controlled
python3 simulation/verify_corner_tracking.py --name corner-unsafe-denied-new --controlled --unsafe-path --planning-margin 0
# Legacy-admission control: deliberately reproduce a tracking guard stop:
python3 simulation/verify_corner_tracking.py --name corner-legacy-new --controlled --planning-margin 0
python3 -m unittest tests.test_exploration tests.test_exploration_path_guard tests.test_corner_evidence -v
# Separate recorded-input SLAM regression, not live Gazebo evidence:
CAREHOME_SLAM_ROTATION_TEST_DOMAIN=151 python3 -m unittest tests.test_slam_rotation -v
```

The 29 November controller-level regression is `verify_transition_tracking.py`.
It uses an unchanged Burger, physical corner fixtures, fresh sensor-built SLAM,
native certificates and real RPP → smoother → collision monitor execution.
Supplied test paths are explicitly controlled inputs, not autonomous planner or
mission evidence. The baseline shortcut breached 0.22 m even against frozen
pre-motion grids: a certified polyline did not certify tracking or braking.

Low-reserve exploration goals now latch a separate real-RPP `Transition` profile.
Existing minimum speed/lookahead (0.05 m/s, 0.25 m), heading alignment and a
stationary hold are supplemented by dual-grid generated-command/stopping checks.
The complete one-second command arc is expanded by a one-second stopping
allowance: 0.05 m at this speed, requiring 0.27 m initially. The recorded
0.223977 m start is refused; no safe execution from it is claimed. The entire
lease plus stopping distance must fit the authoritative remaining budget until
actual reserve is confirmed; predicted crossings grant no credit. A normal
exploration goal losing reserve must terminate before a new transition goal
can take over. The shared ledger, independent 0.22 m guard, normal delivery
`FollowPath`, collision monitor, readiness and ownership remain intact.

Inside the sourced container, use unique output names:

```bash
(cd ros2_ws && colcon build --packages-select carehome_interfaces carehome_navigation --symlink-install)
source ros2_ws/install/setup.bash
python3 -m unittest tests.test_transition_controller tests.test_transition_evidence tests.test_start_transition_bt tests.test_start_transition tests.test_path_connection -v
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 simulation/verify_transition_tracking.py --name transition-straight-new --static-corner --corner-x -1.07 --heading 1.2 --straight-prefix
# Only after the helper exits and its recorder stops:
python3 simulation/transition_tracking_evidence.py simulation/outputs/transition-controller-2026-11-29/transition-straight-new
```

Evidence is retained in `outputs/transition-controller-2026-11-29/`: inputs,
source/library identities, raw recordings, correlated real action results,
sweep audits and failed setups. Ground truth has only the recorder as a
subscriber and is evaluated offline. SQLite is never read during recording.
The oracle requires a matching result, interval coverage and a full stationary
tail in odometry/physical truth; controller rejection additionally requires
ABORTED/NO_VALID_CONTROL and no motion across the velocity chain and body traces.

| Real component check | Actual outcome | Minimum mapped swept clearance |
| --- | --- | --- |
| Legacy RPP shortcut | Guard stop; requirement breached | 0.21664 m |
| Three earlier envelope/profile corners, varied headings/rotation | All succeeded | 0.27218–0.29479 m |
| Fresh-output-gated straight escape | Succeeded | 0.31148 m |
| Insufficient stopping envelope, native path accepted | ABORTED, zero motion | 0.26766 m |
| Moving cancellation, rotated corner | Matching CANCELED | 0.26990 m |
| Post-review budget/selection-hardened build, straight escape | Succeeded | 0.29689 m |

Moving cancellation produced zero command in 0.158 s, stopped physically within
0.204 s and returned the matching CANCELED result after 0.226 s. The post-review
success stopped physically within 0.254 s; its offline physical centre-to-corner
minimum was 0.35856 m. All retained accepted proposals also satisfy the stricter
whole-lease budget check retrospectively; this is separate from the new live
trial. An earlier intended negative began above the envelope, rotated, then
stopped safely on changed map evidence (0.22975 m); its no-motion test failed.
A closer fixture failed native preflight; several setups were outside the
reserve band or failed discovery. None is counted as transition success.

Final build and canonical suite: 297 passed, six opt-ins skipped (three synthetic
costmap probes, two desktop tests, one mapping-interruption test). Duplicate
` 2` files were preserved and excluded from duplicate execution. The separate
scan-admission regression passed using replay, not live Gazebo. Native protocol,
budget and oracle regressions are also distinct from physical trial evidence.
`colcon test` still registers zero tests. All test processes/recorders stopped.
This development envelope has no general safety guarantee and does not resolve
historical mapping/obstacle persistence. No full mission or handover was run.

The subsequent shared-admission fix rejects both recorded 0.223977 m and
0.267668 m starts before navigation: selector candidate counts are now zero,
native replies report `BLOCKED_START`, and the four prior expected failures pass
as ordinary tests. The positive recorded connection remains admissible. One
shared C++ kernel covers start/incoming motion, the full protected connector and
the authoritative remaining distance; Python consumes its eligibility/allowance.
Changed stopping allowance invalidates negative connector caches without renewing
budgets. `CheckExplorationPath` adds one reply field, `stopping_allowance`; rebuild
both interface/navigation packages and do not mix retained old service binaries.

Live component evidence is in `outputs/shared-transition-admission-2026-11-29/`.
The blocked fixture used fresh scans/SLAM and zero navigation submissions; actual
policy/native reassessment ended `FAILED / BLOCKED_START` after 15.016 simulation
seconds with zero attempts and unchanged ledger epoch/episode/remaining distance.
The admissible fixture reached matching real Nav2 success, with minimum swept
mapped clearance 0.284203 m and offline physical centre clearance 0.358902 m;
the final zero command followed the result by 0.024 s and physical stopping by
0.278 s. The blocked fixture stayed stationary (mapped clearance 0.248766 m).
These are controlled
corner components, with guarded setup spins and supplied test paths, not
frontier exploration, room labelling, mission handover or delivery evidence.

Final verification: 316 unique tests, 310 passed and six opt-in tests skipped
(three synthetic costmap, two desktop lifecycle, one mapping interruption).
This combines the default suite with the three separately enabled Nav2 ownership
protocol tests. Both affected packages build; scoped `colcon test` registers zero
tests. An initial unscoped discovery failed on preserved duplicate package trees;
its log is retained. Installed Python/service definitions match final source and
native library hashes match the positive live trial. The final local-grid/stale
hint deadline regression was tested after that trial; it changes blocked-start
classification, not the recorded positive path. All test processes stopped.

Historical preceding-motion analysis found goal 13 began at 0.34256 m mapped
clearance, was at 0.22716 m before its ABORTED result at 141.726 s, and left the
next start at 0.223977 m. Odometry moved and map→odom/costmap evidence changed;
this is not attribution to tracking alone. The current normal-controller fence
would halt on reserve loss earlier (first recorded sample 140.066 s), so the old
closed-loop trajectory is not a prediction of the new controller. An earlier
Transition component also remained stopped at 0.22975 m after changed mapping
pose/evidence. The admission fix does not recover those states or guarantee a
0.27 m terminal margin. No new full mission was launched because this known
blocked-start/recovery limitation remains; readiness/ownership were not bypassed.

Reproduce these components inside the sourced Jazzy container (new output names
preserve the recorded evidence):

```bash
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 simulation/verify_transition_tracking.py --mode fixed --static-corner --corner-x -1.02 --heading 0 --expect-rejection --reassess-blocked-start --output-root simulation/outputs/shared-transition-admission-2026-11-29 --name blocked-new
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 simulation/verify_transition_tracking.py --mode fixed --static-corner --corner-x -1.07 --heading 1.2 --straight-prefix --output-root simulation/outputs/shared-transition-admission-2026-11-29 --name admissible-new
```

Build and run (inside the existing Jazzy container, from the repository root):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install --packages-select carehome_navigation carehome_task_manager
source ros2_ws/install/setup.bash
python3 -m unittest tests.test_residual_readiness tests.test_mission_handover tests.test_exploration -v
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=carehome-residual-mission
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 ros2 launch carehome_navigation mission.launch.py world:=care_home gui:=false rviz:=true destinations_file:=/workspaces/Robot-carehome/simulation/outputs/manual-residual-destinations.json
```

Use the manual room-label procedure below on this run's map; this is semantic
operator input, not autonomous exploration. A delivery request may follow only
an actual delivery ownership grant. No manual success/readiness override exists.

Real verification on 24 November restored the existing Dev Container without
reinstalling Docker or deleting data. The earlier missing-executable diagnosis
was wrong: `open /Applications/Docker.app` outside the sandbox starts the existing
application. The stopped container is `bcd802af3724` (`happy_yonath`); on the Mac,
`docker start bcd802af3724` restores its existing workspace mount and port 6080.
Nav2 was missing from that old container and was installed from the manifests.

Fresh-map diagnosis found valid REP-117 `+Inf` no-return beams discarded by
SLAM Toolbox 2.8.5 occupancy mapping. Fifteen unknown cells intersected the
0.22 m startup disk; waiting stationary for 30 simulation seconds did not change
the grid. Scan-time TF was valid, resolution was 0.05 m and the laser was 0.032 m
behind `base_footprint` (minimum range 0.12 m). This was not a grid-origin error.

`setup.sh` now builds a checksum-pinned 2.8.5 source overlay with the small patch
in `third_party/patches/`: only valid positive-infinite rays clear to the sensor
range threshold, without occupied endpoints or scan-matching features. Raw
`/scan`, invalid/too-close readings, the robot and Nav2 safety remain unchanged.
No startup movement or arbitrary unknown-cell filling is used. The source cache
is under ignored `ros2_ws/build`; network access is needed on its first build.
Frontier goals also reserve Nav2's 0.20 m stopping tolerance in addition to
0.22 m clearance, read from the same bundled Nav2 configuration. Actual-pose
clearance remains 0.22 m. Standalone fixture-pose tests remain separate evidence.
The 19 November results above remain historical.

Reopen the existing Dev Container. From
the repository root inside it (stop other simulation/navigation launches first):

```bash
sudo apt-get update
rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro jazzy -y
bash .devcontainer/setup.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
export GZ_PARTITION=carehome-mission
ros2 launch carehome_navigation mission.launch.py world:=care_home rviz:=true gui:=true
```

This section records the 30 November TurtleBot run. Since 5 December the mission
and `label_destination` default to the custom robot, so to repeat that run add
`robot:=turtlebot3_burger` to the launch and `--robot turtlebot3_burger` to each
`label_destination` command below; without them both use the custom robot and
its larger clearance (see [Exploration with the custom robot](#exploration-with-the-custom-robot)).

View Gazebo and RViz at [the browser desktop](http://localhost:6080/vnc.html?autoconnect=true&resize=scale).
Each launch builds a fresh sensor map with no saved map/SLAM state, AMCL or room
coordinates. The robot selects frontiers autonomously. Do not run teleoperation,
`navigate_to_room` or another action client during this mission. The mission
keeps NavFn out of unknown space; the standalone navigation checks retain Abdul's
original setting. No simulator poses or geometry feed the mission.

In another container terminal, source the same setup files and use domain 74.
Watch `ros2 topic echo /mission/state --field data`. The terminal exploration
outcome must be READY_FOR_DELIVERY_WITH_RESIDUALS or COMPLETE;
PARTIAL/TIMEOUT/FAILED stops without granting delivery.
While EXPLORING or WAITING_DESTINATIONS, label the three required room poses:

```bash
for room in room_1 room_2 room_3; do
  ros2 run carehome_navigation label_destination --room "$room" \
    --file /tmp/carehome_live_destinations.json --ros-args -p use_sim_time:=true
done
```

For each prompt, use RViz **2D Goal Pose** inside the corresponding observed room
and drag its orientation. Pick observed free floor with the 0.42 m stopping disk clear of obstacles/unknown.
This tool records `/goal_pose`; it sends no navigation goal. Coordinates are metres
and yaw radians in SLAM's `map` frame, tied to the live session. The old JSON
room fixtures come from layout/spawn geometry and are never enabled here.
New-session labelling replaces previous-session labels in this temporary file.
After all labels validate and exploration's goal is terminal, the controller
reloads the exact destination snapshot and grants DELIVERY readiness.

After `mission/state` reaches DELIVERING, publish an unobstructed request:

```bash
mission_run_id=$(ros2 topic echo /delivery/ownership --once --field run_id \
  --qos-durability transient_local | head -n 1)
ros2 topic pub --once /delivery/requests carehome_interfaces/msg/DeliveryRequest \
  "{run_id: '$mission_run_id', request_id: clear-room-1, destination_id: room_1, priority: 1, created_at: 0.0}"
ros2 topic echo /delivery/events
```

`created_at=0.0` is a valid explicit run-relative creation time; the request budget
starts at admission. Require both matching raw `nav2_result` (status 4, error 0)
and DELIVERED status/`completion` for the same request/attempt. Feedback alone
cannot demonstrate arrival. Repeat with unique request IDs for other rooms.
Baseline mode remains available as `policy_mode:=baseline` on the mission launch.

For runtime diagnostics, use `ros2 topic info /scan --verbose`,
`ros2 topic info /cmd_vel --verbose`, `ros2 param get /planner_server GridBased.allow_unknown`,
`ros2 param get /bt_navigator use_sim_time`, and
`ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true`.
The velocity route must remain controller/behavior → `cmd_vel_nav` → smoother →
`cmd_vel_smoothed` → collision monitor → `/cmd_vel`. The existing mapping verifier
also checks TF publisher ownership, but its bounded scripted motion is not
exploration evidence. Do not run that verifier beside a live mission.

Stop safely before closing the launch:

```bash
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
ros2 topic echo /mission/state --field data
```

Wait for STOPPED and `navigation_quiescent=true`, then Ctrl-C the launch. A stop
service acknowledgement alone does not prove goal termination. Readiness leases
expire in 3 steady seconds if the mission process disappears; unresolved action
results or uncertain ownership must be reconciled externally before another run.

For the still-outstanding integrated obstruction checks, first finish fresh-map
exploration/labels in the clear world, then add the trolley through Gazebo's GUI
in Room 2's doorway. Submit an urgent Room 2 request and a lower-priority Room 1
request with unique IDs. Observe actual `/delivery/blockage` and require matching
terminal cancellation before postponement/replacement, another delivery, then
bounded retry failure/alert. For a separate temporary-obstruction run, remove the
trolley before the 30 s detector stall plus 20 s policy grace elapse; require
recovery without postponement. The obstruction is scenario setup only. Never
publish injected blockage messages as evidence for these real scenarios.
Starting with `world:=care_home_blocked` may leave residual unreachable frontiers
and deliberately prevent handover; it is not the clear-exploration-first test.
The existing `verify_delivery_blockage.sh` remains a separate fixture-coordinate,
no-exploration check; it does not verify mission handover.


## Runtime verification — 24 November 2026

The first table records the earlier runtime-recovery runs; patched-build results
appear in the fresh-map follow-up below.

The navigation/delivery scenarios below used the existing TurtleBot3 and real Nav2. Blockage
scenarios consumed the actual `progress_detector`; no blockage observations or
action results were injected. Simulator pose checks were evaluation only.

| Check | Actual outcome |
| --- | --- |
| Abdul's Room 1 goal | SUCCEEDED/error 0, inside Room 1, 48.2 s |
| Standalone clear delivery | Rooms 3, 2, 1 reached in 256.7 s; 256 PROGRESS, zero BLOCKED samples |
| Eight-second physical trolley | Room 2 reached in 126.21 s; ten brief BLOCKED samples then recovery, no postponement; minimum footprint clearance 0.246 m |
| Persistent physical trolley | Room 2 postponed twice after terminal cancellation; Room 1 delivered; third Room 2 attempt ended in 300 s admission timeout/failure with staff alert; minimum clearance 0.212 m |
| Late physical removal after first BLOCKED | FAILED after three attempts despite confirmed trolley removal; recovery limitation remains |
| Initial fresh autonomous mission, before mapper fix | FAILED before first frontier goal in three launches: unknown startup footprint cells; zero delivery grants; final teardown clean |
| Initial manual-label / positive-handover check | Not reached before the mapper fix; follow-up evidence below |

The standalone delivery checks deliberately use Abdul's marked **test-fixture**
coordinates and explicit test grants. They are real robot motion/detector evidence,
but do not establish operator labelling or an exploration-to-delivery mission.
The persistent audit separately confirmed matching terminal Nav2 cancellation
before each postponement and before the reachable replacement goal. Do not infer
an exploration completion or clinical delivery from these checks.

Commands actually used inside the restored, sourced container, from the repo root:

```bash
bash .devcontainer/setup.sh
bash .devcontainer/verify.sh
bash .devcontainer/verify_adaptive.sh
(cd ros2_ws && colcon test --packages-select carehome_interfaces carehome_task_manager carehome_simulation carehome_navigation && colcon test-result --verbose)
ROOM=room_1 RVIZ=true bash simulation/verify_navigation.sh
SCENARIO=clear bash simulation/verify_delivery_blockage.sh
bash simulation/verify_delivery_blockage.sh
```

The first two verifiers include mocks and are **not** physical navigation evidence.
Colcon registers zero tests across all four packages. The final Python 3.12.3
suite passed all 205 tests with no skips using the opt-in flags below (start with
the desktop stopped; these tests start/stop their own Xvfb/VNC). Earlier default
runs skipped the two desktop tests and mapping-interruption test; the final run
enabled all three. Native TF tests use synthetic TF publishers and are not
navigation evidence.

```bash
RUN_DESKTOP_INTEGRATION=1 RUN_MAPPING_INTEGRATION=1 python3 -m unittest discover -v
bash .devcontainer/desktop.sh
```

Ad-hoc read-only runtime
observers, physical-obstacle scenario scripts, complete logs, snapshots and the
preserved initial patch/source archive are under
`simulation/outputs/runtime-recovery-2026-11-24/` (ignored by Git, persistent on
the host). From a sourced container terminal, the recorded scenario commands are:

```bash
python3 simulation/outputs/runtime-recovery-2026-11-24/mission_runtime_observer.py --run-name exploration-1
python3 simulation/outputs/runtime-recovery-2026-11-24/temporary_physical_obstruction.py
python3 simulation/outputs/runtime-recovery-2026-11-24/temporary_short_obstruction.py
```

The late-removal script is expected to reproduce the recorded recovery failure,
not a passing scenario. Its teardown also logged a ros_gz_bridge mutex assertion.
No completion/clearance thresholds, robot/world files, Nav2 parameters or detector
algorithm were changed to obtain these results. The focused runtime fix reuses
the existing C++ observer for Jazzy's missing Python publisher GIDs and stops the
launch if that observer exits; repeated shutdown events are suppressed.


The original patch and 126-file source backup remain unchanged in that evidence
directory. `runtime-work-against-main.patch` is that historical run's delta against fetched
`origin/main` c968a1f, including the earlier mission implementation and focused
runtime fixes. It was checked on a clean main snapshot with `git apply --check
-p2`. To preserve the dirty `nur` checkout, create a separate review worktree from
`origin/main` and apply this historical delta there with `git apply -p2`; it does
not contain subsequent work and is not the current checkpoint. Do not cherry-pick
Abdul's commits, which main already contains. No staging, commits, resets or pushes
were performed during this work. All ROS/Gazebo/test processes were stopped;
Docker, the existing Dev Container and normal browser desktop remain available.



### Bounded planning-start transition — 27 November 2026

The previous fresh mission remains **PARTIAL**: its master clearance was
0.306 m, above execution's 0.22 m but below planning's 0.32 m. The stopped grids
contain a certified reserve-safe seed 0.0213 m away; this is offline geometry,
not a replayed navigation success. Selection now seeds its eroded graph through
safe bounded connections. `ExplorationPlanClear` independently checks returned
paths; the original execution guard and 0.42 m stopping disk are unchanged.
The default 0.5 m transition bound is one current fixed controller lookahead,
not permission to navigate indefinitely below reserve. Continuous odometry
accounts for travel across replans/halts; discontinuities fail closed.

All evidence/backups are in `outputs/start-transition-2026-11-27/`.
Initial prototypes exposed roundoff and conservative per-cell witness rejection;
these failures remain recorded. Static-wall starts 2–4 sent no goal because
unknown cells prevented a valid stopping endpoint. The final short fixture
first performs a guarded sensing turn in an open arena, then creates physical
collision/visual walls. Neither grid is edited; targets use live observed cells.
This is a manually specified component test region, **not frontier exploration**.

- `live-exit-7`: Nav2 SUCCEEDED/error 0; reserve established after 0.1263 m
  odometry travel (limit 0.5 m), then normal planning resumed. Forty planning
  audits, zero rejections; offline simulator pose confirms 0.6387 m movement.
  Minimum audited SLAM/master disk clearance: 0.2869/0.2461 m.
- `live-no-exit-2`: the returned corridor connection was rejected by the
  non-approach certificate; Nav2 ABORTED, zero new follower goals, zero nonzero
  commands and zero physical displacement after the test request. It does not
  establish exhaustive planner infeasibility. Bounded reserve exhaustion is
  separately covered by native geometry/BT regressions.

Final affected-package build passed. The full unittest suite ran 280 tests:
274 passed; six desktop, topic-routing and mapping-interruption opt-ins were
skipped. All 38 focused checks passed without skips, including the separately
retained execution guard. `colcon test` registers zero tests for this package;
its empty success is not the unittest result.

Both recordings were checked after shutdown for scans, TF, map, full master
snapshots, costmaps, paths and terminal-result events, with no missing snapshot
references. Final launches/recorders exited 0 without teardown aborts. No full
mission, room labels or delivery handover were attempted. The certificate is
sufficient and conservative; some safe curved transitions can still be rejected.
Historical SLAM obstacle persistence and the candidate 2 m loop window remain
separate, unvalidated reliability issues. Readiness/retry/deadline rules did not
change.

Inside the sourced Jazzy container, use unused output names:

```bash
cd /workspaces/Robot-carehome
(cd ros2_ws && colcon build --packages-select carehome_navigation)
source ros2_ws/install/setup.bash
python3 -m unittest tests.test_start_transition tests.test_start_transition_bt tests.test_exploration_path_guard -v
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 simulation/verify_start_transition.py --case exit --name exit-new
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 simulation/verify_start_transition.py --case no-exit --name no-exit-new
# Offline only, after the matching recorder has stopped:
python3 simulation/outputs/start-transition-2026-11-27/audit_short.py simulation/outputs/start-transition-2026-11-27/exit-new
```


### One fresh end-to-end start-transition trial — 27 November 2026

`outputs/end-to-end-transition-2026-11-27/` preserves the sole new mission,
173 frozen source files, source/install identity, configuration, commands and
raw recording. No mission code, robot or parameters changed. Four packages
built; 63 installed Python/launch/config/interface files matched source, and
installed native libraries matched build outputs. Forty-seven preflight checks
passed without skips, including all three previously skipped managed-topic
checks. Two desktop restart tests remain unrun to preserve the active display;
the other skipped check targets the standalone scripted mapping verifier, which
this mission does not invoke.

The mission ended **PARTIAL at ROS 151.588 s**, before any handover: 84 accepted
Nav2 goals, three SUCCEEDED and 81 ABORTED. All 84 results match their request,
attempt and recorded action UUID/status; the last terminal result was at
134.904 s, before the quiescent stop. There were 199 residual frontier cells,
21.795 m² known and 8.725 m² unknown within the map extent. All three resident
room interiors remained unobserved; **no manual room labels were entered**.
Readiness stayed false, delivery ownership was never granted, and no delivery
request/status or physical arrival occurred. This does not demonstrate handover.

The bounded escape itself worked: full reserve was confirmed at 46.384 s after
0.0736 m travel. Forty-five accepted transition audits had no bound violations;
maximum reported travel was 0.2835 m, and maximum accepted travel plus proposed
connection was 0.3299 m against the unchanged 0.5 m limit. Later returned paths
prevented progress: 77 non-approach/obstruction rejections, two invalid or
discontinuous odometry refusals, one endpoint and one path-connection rejection.
At 51.396 s the actual initial connector decreased master clearance from
0.3129 to 0.3080 m: nominal execution clearance held, but the required
non-approach condition failed. The final connector also reduced clearance.
The last survey still contained 231 proposals, but the existing policy reached
31 attempted bins / 78 deferred poses and reported bounded PARTIAL. This is a
returned-path/start-connection blocker, not evidence of complete exploration or
an invitation to relax the guard. Historical SLAM obstacle persistence remains
separate.

After recorder shutdown, integrity, topic coverage, late sensor coverage,
sequence continuity and all accepted-check costmap references passed.
`actual-mission-audit.json` contains the terminal correlations and exact blocker
grids/path stamps; `actual-runtime-parameters.json` records unchanged thresholds,
retries/deadlines and the candidate 2 m loop window. Ground truth was recorded
only for offline evaluation and supplied no navigation input.

Nav2's lifecycle shutdown RPC remained pending at its 15 s test-teardown bound;
SLAM deactivate/cleanup succeeded. Subsequent SIGINT stopped launch and recorder
with exit 0 and no abnormal child exits. Cleanup's later "operator requested
mission stop" and inactive-SLAM health messages occurred after PARTIAL/STOPPED;
they are not the mission failure. No second mission or parameter tuning followed.

Actual single-run command, inside the sourced Jazzy container (already consumed;
the exclusive marker prevents reuse):

```bash
python3 simulation/outputs/end-to-end-transition-2026-11-27/run_once.py
```


### Returned start-connection follow-up — 27 November 2026

Evidence/backups: `outputs/connector-admission-2026-11-27/`. No full mission was
run. Installed NavFn 1.3.14's coordinate round-trip reproduces the recorded
snapped start (-0.75, -1.25): 30.37 mm from the timestamp-aligned base estimate,
versus 1.62 mm estimated motion/correction before the cited guard check. The
master metadata representation difference is only 0.18 µm. This is planner-grid
start alignment plus nearest-polyline connection construction, not evidence that
the global route must approach the obstacle. Twelve distinct destinations
repeatedly used one nearly identical bad connection.

All 77 recorded non-approach failures have a forward connection satisfying the
original rule, remaining distance and full suffix/endpoint constraints. Their
reserve-exit lengths are 14.5–102.2 mm. The cited connector's master clearance
falls 0.3129→0.3080 m; the alternative reaches reserve after 14.5 mm. Native
regressions retain three source fixtures, with no simulator geometry/truth input.
The historical mission remains PARTIAL; replay is not new mission evidence.

Exploration now constructs an explicit certified prefix before `FollowPath`,
retains the raw suffix/endpoint, and records the actual path on
`/mission/validated_path` (raw NavFn input stays `/plan`). Both the unchanged
0.22 m execution guard and controller consume that exact path. Known unchanged
rejected geometry is memoised; new goals cannot send the failed raw connector
to the follower. Existing candidate budgets are unchanged.

Nondecreasing clearance remains a conservative **admission assumption**. It is
not a proven tracking requirement: applying it to an uncommanded perpendicular
reconnect caused repeated path replacements. An admitted prefix now remains
stable only within the same odometry episode, with full current-grid anchored
certification, exact 0.22 m swept robot-to-path validation, deviation ≤existing
0.10 m allowance, and sufficient remaining distance to reserve. The 0.42 m
endpoint, normal 0.32 m suffix, 0.5 m distance bound and independent guard remain.
The allowance is a development choice, not a generally validated error bound.
A bounded 20 ms odometry/TF sample synchronisation retains the 100 ms freshness
and gap checks; it changes no mission deadline.

- Ordinary live exit 1 reached its goal but needed no repair; it is **not**
  counted as reproduction. Exit 2 found no matching unperturbed connector and
  sent no motion goal. Controlled exit 3 reproduced the mismatch but failed
  after 63 replacements and a one-sample odometry/TF arrival race; all logs remain.
- `live-stable-exit-4`: controlled half-cell planner-start offset (+25,+25 mm),
  **real NavFn output and real FollowPath**, not a fresh NavigateToPose mission.
  Raw connection rejected; one constructed path then succeeded (action status 4,
  error 0), with one follower goal and 0.8153 m offline-confirmed physical motion.
  All 63 accepted executed-path verdicts reproduce; original endpoint unchanged.
  Maximum observed tracking deviation 10.36 mm; reserve travel ≤0.07244 m; zero
  guard rejections. The start perturbation is test input, not localisation.
- `live-no-exit-final`: unperturbed real NavigateToPose in the physical corridor
  aborted at admission, with zero new follower goals, nonzero commands or
  physical movement. The tracking latch cannot admit a new uncertified path.

Final build and full unittest suite passed: 282 run, 279 passed, three unrelated
opt-ins skipped (two desktop restarts, one standalone mapping-verifier interrupt).
Both final bags passed post-stop coverage/snapshot checks; launch/recorder exit
0 and no test processes remained. Historical SLAM obstacle persistence and
complete exploration/handover remain unverified. No robot, readiness, retries,
deadlines or delivery-mode configuration changed.

Inside the sourced container, use unused names:

```bash
python3 -m unittest tests.test_path_connection tests.test_start_transition_bt tests.test_exploration_path_guard -v
python3 simulation/verify_start_transition.py --case exit --controlled-navfn-start --require-connector-repair --name connector-positive-new --output-root simulation/outputs/connector-admission-2026-11-27
python3 simulation/verify_start_transition.py --case no-exit --name connector-negative-new --output-root simulation/outputs/connector-admission-2026-11-27
```

### One fresh mission with the connector fix — 27 November 2026

Evidence: `outputs/end-to-end-connector-2026-11-27/fresh-mission-1/`.
One unknown-map mission ran with unchanged configuration, no saved SLAM state,
planner-start perturbation, teleoperation or ground-truth navigation input.
Four packages built; all 49 mission preflight tests passed with no skips.
Source/install comparisons matched 63 files and all four checked native binaries.
The full 282-test suite result in the preceding section is from the connector
component verification, not a second full-suite run for this mission.

The run ended **PARTIAL at ROS 1036.744 s**, before the 1200 s exploration limit:
49 NavigateToPose successes and 81 aborts, all 130 accepted goals correlated to
matching terminal results/action UUIDs. The last result preceded the terminal
mission decision. Final survey: 82 frontier cells, 11 geometric candidates,
63 attempted bins and 122 deferred poses; 106.3325 m² known and 13.7650 m² unknown
within the map extent. These areas are grid inventories, not ground-truth coverage.
Remaining frontiers were blocked, unchanged or had exhausted attempt budgets;
this was not classified COMPLETE or operationally ready.

Room labels were **manual semantic input**, entered by the assistant acting as
operator through the normal label utility's `/goal_pose` input, not autonomous
room recognition or RViz mouse clicks. Lower/middle/upper eastern observed
interiors supplied map poses `(5.4,0)`, `(5.4,3.8)`, `(5.4,7.7)` at ROS
365.634/377.956/381.320 s. Each live stopping disk was checked; source maps,
manual-input notes and label events are retained. Exploration retained ownership.
The readiness assessment never passed; no delivery ownership, request, Nav2
delivery success, DELIVERED status or physical-arrival result exists for this run.

Planning admission rejected 41 endpoints, 27 remaining paths, three transitions
that approached an obstacle/were obstructed, one exhausted transition budget,
and eight current footprints. Alternatives allowed further progress after early
rejections. There were 28 connector constructions, 456 accepted transition checks
and no accepted distance-bound violation; maximum accepted travelled distance plus
remaining connection was 0.497669 m against 0.5 m. Observed connector tracking
deviation peaked at 19.772 mm, not a validated tracking bound.

The first recorded hard-clearance loss was ROS **986.508 s**: estimated position
`(6.491237,0.868790)` was 0.219805 m from a lethal master-costmap cell rectangle,
inside the unchanged 0.22 m disk. SLAM clearance was 0.262840 m. The preceding
accepted check had master clearance 0.222497 m. Later master checks remained
unsafe; final readiness reported no conservative dual-grid route from the current
footprint. This is a current-pose/master-obstacle disagreement, distinct from
the earlier nearest-connector construction failure. The sensor/localisation
cause and physical contact are **not established** by this clearance audit.
No safety, retry, deadline, completion or readiness setting was changed.

Post-stop controller audit matched 8424/8426 debug frames to validated path
geometry using recorded TF without fitting or ground truth. All 216 matched
constructed-path frames (27 path versions; prefix visible in 167 frames) have
matching independent execution-guard records. Two ordinary-path frames remain
unmatched; 24 other ordinary-path frames lack a same-stamp guard audit (the guard
coalesces identical geometry/grid verdicts). Whole-stream path identity is not
claimed. The executed XML passes `validated_path` to both guard and FollowPath.

Recording integrity, required-topic timestamps, guard costmap snapshots and
mission-event sequence checks passed **after recorder shutdown**. Seven requested
topics emitted no messages: delivery requests/status/blockage (delivery never
started), local costmap update topics, curvature lookahead and collision-monitor
state; full local costmaps and velocity routes were recorded. Live graph evidence
showed ground truth subscribed only by the recorder. All launch children and the
recorder exited cleanly; the navigation lifecycle shutdown service exceeded its
15 s observer wait, then processes exited on SIGINT. SLAM deactivated/cleaned up.
Final graph/process audit found no test processes. Observer exit 2 means the
mission did not achieve delivery, not recording success or a teardown crash.

Actual launch (inside the sourced container; domain 87, partition
`carehome-runtime-fresh-connector-e2e-1`):

```bash
ros2 launch carehome_navigation mission.launch.py world:=care_home rviz:=true gui:=false destinations_file:=/workspaces/Robot-carehome/simulation/outputs/end-to-end-connector-2026-11-27/fresh-mission-1/manual-destinations.json
```

The recorded `run_once.py` wrapper refuses reuse; no second mission was launched.
Post-stop audit commands, from the sourced repository root:

```bash
python3 simulation/outputs/end-to-end-connector-2026-11-27/verify_mission_recording.py simulation/outputs/end-to-end-connector-2026-11-27/fresh-mission-1
python3 simulation/outputs/end-to-end-connector-2026-11-27/audit_outcome.py
python3 simulation/outputs/end-to-end-connector-2026-11-27/audit_final_clearance.py
python3 simulation/outputs/end-to-end-connector-2026-11-27/audit_controller_paths.py simulation/outputs/end-to-end-connector-2026-11-27/fresh-mission-1 simulation/outputs/end-to-end-connector-2026-11-27/fresh-mission-1/controller-path-audit.json
```

The reviewed 108-file manual checkpoint inventory, hashes and inclusion scope
are in `outputs/end-to-end-connector-2026-11-27/manual-checkpoint-source-files.md`
and `.json`. It includes imported implementation, build/launch wiring, tests,
fixtures and the pinned mapper patch; generated outputs are excluded. No code
or configuration was changed for this run. Backups and frozen run source remain
alongside the evidence; nothing was staged, committed, merged or pushed.

### Shared remaining transition allowance — 28 November 2026

Evidence/backups: `outputs/transition-budget-2026-11-28/`. No full mission was run.
The previous PARTIAL recording remains unchanged. At its final rejection,
0.149072 m remained; the nearest reserve-safe **raw NavFn waypoint** was
0.244905 m away. This did not prove that no other connector existed.
On the same recorded SLAM/master grids, the generic bounded reserve-cell search
certifies a complete alternative prefix and reserved suffix, establishing reserve
after 0.064156 m. Before/after installed-NavFn checks over all 183 selector poses
changed from zero to 183 certificates. This is frozen recorded-input evidence,
not a replayed robot trajectory or a full-mission success.

Selection and native admission now use the same persistent odometry authority.
The candidate gate checks a real planner path with the native connector before
NavigateToPose; failed unchanged preflights consume no navigation attempt.
Replans, cancellation and replacement trees cannot renew the allowance. Caller
geometry/limit changes and stale/restarted state are rejected. The execution
guard, 0.22 m clearance, 0.32 m reserve, 0.5 m bound, Nav2/SLAM configuration,
readiness, navigation retry limits and deadlines remain unchanged.

- Three affected packages built; **299 unittest tests: 293 passed, six skipped**
  (three synthetic costmap opt-ins, two desktop checks, one standalone mapping
  interruption check). Managed ownership opt-ins ran. Colcon registered zero
  tests. Source/install identity matched 65 files and five native binaries.
- Real positive component: native preflight and candidate gate accepted, Nav2
  succeeded, final reserve held in both grids. Offline physical displacement:
  **0.642 m**; maximum accepted travel plus remaining connection: **0.165 m**.
- Real negative component: physical narrow corridor rejected before navigation
  submission, no new controller goal or physical movement. Repeating identical
  evidence used no additional preflight work. This live negative is geometric;
  exhausted-distance and stale-state cases are labelled protocol regressions.
- Both stopped bags passed integrity/topic/timestamp audits. There were no native
  guard rejections or accepted transition-bound violations. These were component
  checks, with no room labelling, readiness override, handover or delivery.

Reproduce the focused checks inside the built Jazzy container:

```bash
RUN_NAV2_OWNERSHIP_INTEGRATION=1 python3 -m unittest discover -v
python3 -m unittest tests.test_transition_budget tests.test_candidate_preflight tests.test_start_transition_bt -v
# Retained adapter of verify_start_transition.py; physical fixture, unchanged robot:
python3 simulation/outputs/transition-budget-2026-11-28/live_component.py --case exit --name NEW-positive --output-root simulation/outputs/transition-budget-2026-11-28
python3 simulation/outputs/transition-budget-2026-11-28/live_component.py --case no-exit --name NEW-negative --output-root simulation/outputs/transition-budget-2026-11-28
```

The complete mission with this change remains untested; historical obstacle
persistence and the candidate 2 m loop-search setting remain separate limitations.

### Bounded candidate accounting and one mission — 28 November 2026

Source/backups and focused evidence: `outputs/candidate-work-budget-2026-11-28/`.
The stopped 27 November recording reproduces five exhausted 0.5 m bins excluding
11 candidates, eight with untried 5 cm keys. The runtime survey and installed
NavFn plugin select/certify an alternative from those recorded grids without a
hard-coded direction or goal. The original recording remains PARTIAL.

The correction counts at most three attempts per 5 cm pose and retains coarse-bin
counts for logging. A fixed `3 * ceil(1200 / 15) = 240` work cap and the existing
1200 s deadline bound the mission; evidence changes never reset counters.
Native-confirmed initial failures can reconsider only that endpoint after changed
cell-anchored start evidence. An unsafe prototype that inferred common NavFn
connections from survey roots was rejected in review and preserved in the evidence,
not installed. Native negative memoisation tests exact connector geometry and
never skips other joins or suffix validation. It does not preplan unseen endpoints.
Clearance, independent guard, robot, SLAM/Nav2 configuration, readiness and delivery
policy were unchanged. The 2 m loop-search window remains a candidate setting.

- Final full unittest run: **289 tests, 283 passed, six skipped**. Skips: three
  synthetic-costmap opt-ins, two desktop restart checks and the separate scripted
  mapping-interruption check. Managed topic-goal ownership tests ran. Mission
  preflight: **86 passed, no skips**. Four packages built and 63 installed files /
  four native binaries matched. `colcon test` completed with **zero registered
  tests**; it is not evidence for the unittest results. Failed red/prototype and
  intermediate native-phase assertions remain alongside the final passing logs.
- Real blocked-corridor check: Nav2 aborted before FollowPath, with no nonzero
  commands or offline physical motion. Real autonomous selector component: a
  previously untried pose in a bin already used three times reached Nav2 success
  at ROS 267.916 s, with **1.422873 m** offline physical translation. Its history
  was real, not seeded or mocked. This bounded component was stopped deliberately;
  it is not full-exploration or handover evidence.

Exactly **one** fresh full mission followed, preserved in
`outputs/candidate-mission-2026-11-28/fresh-mission-1/`. It ended **PARTIAL at
ROS 662.792 s**, because the fixed 240-attempt cap was exhausted: 26 Nav2 successes,
214 aborts, all 240 matched to terminal action results before exploration stopped.
Four successes used new pose keys beyond the former bin quota. The final map had
170 frontier cells, 59.825 m² known and 35.675 m² unknown within its extent.
Manually associated labels were entered only for observed Room 1 `(5.2,-0.1)` at
210.956 s and Room 2 `(5.4,3.8)` at 305.100 s, using the normal label utility with
retained sensor-map evidence. Room 3's interior remained unobserved/unlabelled.
No readiness or delivery ownership was granted, no request was published and no
DELIVERED/physical-arrival result exists for this run. No parameters were tuned,
no readiness override was used and no further mission/debugging cycle followed.

The first non-approach rejection at 385.754 s was followed by further successes;
the last success was goal 57 at 466.672 s. The next 183 goals aborted. There were
188 start-connection admission rejections overall. At the last rejection, both
0.22 m current disks were clear (master 0.257993 m), but only **0.149072 m** of
transition travel remained. The nearest reserve-safe raw waypoint was 0.244905 m
away, so no raw forward join passed that distance prefilter. Selection still used
the nominal 0.5 m transition bound; this remaining-budget mismatch is unresolved.
Eleven waypoints passed the nominal distance prefilter, which is not a complete
connector/suffix certificate. Exact native negative-cache hits were zero in this
live run; repeated planning work remains a limitation. The execution guard and
0.5 m bound were preserved; maximum accepted travel plus connection was 0.437247 m.

Post-stop recording checks passed with no missing required topics/event sequences.
All 3984 controller debug frames matched validated geometry using recorded TF
without fitting; all 187 matched constructed-path frames had independent guard
records. Four cross-topic ordering cases used publisher generation stamps;
same-stamp guard audits for ordinary restamped geometry can be coalesced.
Navigation/SLAM lifecycle shutdown, launch and recorder completed cleanly; final
graph/process audits found no test processes. Ground truth was recorder-only live
and used for offline evaluation. Remaining failures and source identity are in
`actual-mission-audit.json`, `failure-summary.json` and `recording-audit.json`.

Inside the sourced Jazzy container, focused source checks are:

```bash
python3 -m unittest tests.test_candidate_work_budget tests.test_path_connection tests.test_start_transition_bt -v
RUN_NAV2_OWNERSHIP_INTEGRATION=1 python3 -m unittest discover -v
```

Actual launch/recording commands are retained in each run's `invocation.json` and
`recording-command.json`. The full-run `run_once.py` refuses reuse. The reviewed
main-relative checkpoint overlay and exact **manual-only** commands are under
`outputs/candidate-work-budget-2026-11-28/checkpoint-review/`; unchanged Abdul
imports are excluded. No staging, commit, merge or push was performed.

### Fresh-map startup follow-up (continued 25 November)

The stationary diagnostic used scan-time TF and the actual grid origin
(-1.8651, -2.0227), resolution 0.05 m, raw 360-beam scan (253 finite, 107 positive
infinite), minimum/maximum range 0.12/3.5 m and laser offset (-0.032, 0, 0.182).
Fifteen unknown cells intersected the 0.22 m disk, with no occupied cell there.
Thirty simulation seconds produced one unchanged grid content hash. Karto's
missing no-return ray tracing/bounds caused the startup holes; waiting alone did
not resolve them. The pinned native patch preserves raw infinity and beam indices,
clears valid no-return rays without occupied endpoints, and excludes nonfinite
matching points. NaN/too-close sectors remain unknown. A finite-range adapter
trial was withdrawn because it could create false scan-matching features.

The first native run reached four frontiers but failed actual-pose clearance:
Nav2 stopped within its legitimate 0.20 m tolerance, about 0.103 m from a mapped
wall. Frontier endpoints now reserve 0.42 m; the original 0.22 m requirement and
Nav2 safety file are unchanged. Subsequent runs exposed callback starvation:
fresh odometry was 0.506/0.678 s ahead of the processed clock. Active goals no
longer trigger unused surveys, and exact disk erosion now uses row bits. On the
recorded 200×212 grid, the full survey result is identical and median time fell
from 0.554 s to 0.082 s. Health limits are unchanged. A later run exposed a different transient: corrected
TF jumped about 2.37 m at 431.0–431.5 s while the last grid was stamped 430.6 s.
After terminal navigation, a footprint mismatch now holds stationary for at most
5 simulation seconds, requiring a newer grid and the original clearance before
any new goal. Persistently unsafe evidence fails; no completion/readiness test is
relaxed. This wait also covers fresh-start map/TF alignment.

| Follow-up check | Actual outcome |
| --- | --- |
| Native mapper, before stopping-margin fix | Four real Nav2 successes, then FAILED clearance; no grant |
| Stopping margin, original repeated surveys | 12 successes before health stop at 220.8 s; isolated replay: 19 successes, two aborts, health stop at 418.2 s |
| Lazy surveys, before faster erosion | 36 successes, five aborts; health stop at 894.4 s during a quiescent survey period; no grant |
| Faster erosion, before reconciliation wait | 23 successes, one abort/error 103; FAILED against a grid older than the corrected TF; no grant |
| Final fresh-map replay with bounded reconciliation | PARTIAL at 839.416 simulated seconds (847.9 wall seconds): 37 successes, one terminal cancellation, 311 residual frontier cells; healthy/quiescent stop; zero delivery grants |
| Manual RViz labels | Unknown-space selection rejected; all three room labels accepted in the live session; delivery stayed withheld during exploration; later map correction invalidated Room 3 and was reported |
| Removal during eligible postponement, Room 2 only | Terminal cancellation/postponement 123.978 s, removal 123.994 s, retry eligible 143.978 s; FAILED after three attempts at 311.942 s, before the 616.254 s deadline |
| Eligible removal with replacement delivery | Terminal cancellation/postponement 110.946 s, removal 110.952 s, eligibility 130.946 s; Room 1 SUCCEEDED/error 0 at 123.664 s; Room 2 failed its three-attempt budget at 304.990 s, before deadline 614.458 s; staff alert logged |
| Failed request duplicate | After removal and terminal failure, exact duplicate observed for 25 simulated seconds: still FAILED; total submissions stayed four (three Room 2, one Room 1) |
| Eight-second obstruction, patched build | Reached Room 2 on attempt three (SUCCEEDED/error 0, inside room), 221.69 wall seconds; minimum evaluation clearance 0.457 m; **scenario failed** because it postponed twice |
| Source checks | Five packages build; 216 unittest/native checks pass with all desktop/mapping opt-ins, no skips; zero registered colcon/CTest tests |

The older “late removal” was at 113.000 s, **before** retry exhaustion at
298.926 s and its 615.960 s deadline. It was a recovery failure, not removal after
a terminal failure. The focused terminal-boundary regression confirms that
readiness changes, time and an exact duplicate cannot restart a failed request.

Follow-up source archives, two patch baselines, native red/green tests, raw
mission/action events, manual-label screenshots and physical-obstacle logs are
preserved under `simulation/outputs/exploration-startup-2026-11-24/`. The archive
and patches are outside `/tmp`; previous backups remain intact. The patch against
fetched `main` excludes Abdul's already-present changes and was apply-checked
against an exported main tree, without changing branch pointers or the index.

The final map audit found **zero safe reachable stand-off candidates**, including
alternate candidates within each remaining frontier cluster. PARTIAL therefore
means insufficient certified progress in this sensor-built map, not full coverage.
The latest replay observed no unsafe-map sample, so the bounded reconciliation
path is regression-tested but its real recovery trigger was not reproduced.
All three room labels were manually demonstrated in the earlier live session;
one later failed clearance after a map correction. Positive COMPLETE-to-delivery
handover and delivery after that handover remain **unverified and blocked**.
Do not inject completion or grant readiness manually to bypass this result.

Recorded fresh replay (inside the sourced container):

```bash
python3 simulation/outputs/exploration-startup-2026-11-24/mission_runtime_observer.py \
  --run-name native-mission-6 \
  --destinations-file /workspaces/Robot-carehome/simulation/outputs/exploration-startup-2026-11-24/native-mission-6-destinations.json \
  --wall-timeout 1800
```

The normal launch/view/manual-label commands remain in **Autonomous mission**
above. The existing deadline and frontier/completion limits are unchanged.

The eligible-removal test used actual `progress_detector` output and the existing
standalone fixture-pose launch. Recorded retry routes included unknown space
(the standalone `allow_unknown=true` mode): 7.13 m initially, 22.36 m at failure.
The sampled trolley-core cells were unknown initially and free by failure; these
records do not establish a retained occupied trolley cell as the cause. This is
not a successful recovery or a full-mission handover check. The short-case detector
reported 31 s without progress, then route growth from 6.83 to 15.70 m; eventual
arrival did not satisfy the no-postponement requirement. These remain blockers,
with detector, policy and Nav2 safety settings unchanged. Ground truth supplied
only arrival/clearance evaluation, never localisation or navigation feedback.

The two follow-up physical runs were invoked separately after the mission stopped:

```bash
python3 simulation/outputs/exploration-startup-2026-11-24/postponed_physical_removal_2.py
python3 simulation/outputs/exploration-startup-2026-11-24/temporary_short_obstruction.py
```

The pinned SLAM source lives under ignored build storage and needs an explicit
base path when invoking colcon tests (ordinary discovery sees four care-home
packages). The final check included all five packages and each registered zero
tests; the 216 checks ran through unittest discovery, including native helpers.

```bash
slam_source_dir=$(python3 .devcontainer/prepare_slam.py)
(cd ros2_ws && colcon test --base-paths src "$slam_source_dir" \
  --packages-select carehome_interfaces carehome_task_manager carehome_simulation carehome_navigation slam_toolbox \
  && colcon test-result --verbose)
```

Final cleanup found no test processes or ROS graph nodes in domains
74, 82, 87, 88, 89 and 93. Docker data and the normal browser desktop were retained.

## Recovery and frontier audit — 25 November 2026

Both original failures were reproduced with the real progress detector and Nav2.
In the eight-second baseline, the trolley existed at 59.900–67.900 s, but fresh
BLOCKED observations continued at 91.900–111.960 s (no progress) and
136.900–156.990 s (route growth). Each sustained the configured 20 s grace; 3 s
observation expiry, attempt correlation and terminal-only goal release worked.
Scan-time TF projection showed clear rays through the former trolley face while
historical occupancy persisted. The earlier trolley-core sampling had missed
that western face. This was not evidence surviving expiry or history reused
across attempts.

Both costmaps now accept valid +Inf no-returns. Global maximum fusion also kept
historical SLAM obstacles despite live clearing. `LiveObstacleLayer` preserves
Nav2 marking/ray tracing but fuses free cells only from fresh scan rays, then
expires those free cells and restores static costs next update. Occupied memory
is retained. Stock overwrite was rejected because a native regression proved
old free cells could hide newer map occupancy. Stale/future stamps, invalid
ranges, unseen walls, farther finite walls and unknown cells have native guards.
Global footprint clearing is disabled and ray clearing stops at 2.4 m inside the
2.5 m marking range. Robot geometry, local footprint handling, collision monitor,
detector thresholds, 20 s grace/cooldown and three-attempt limit are unchanged.

Final real Gazebo replays used the **standalone 300 s request budget** and the
same final configuration. Times below are simulated run seconds. Fixture room
poses are separate from the manual-label mission.

| Scenario / evidence folder | Actual result |
| --- | --- |
| Eight-second obstruction, `confidence-short-1` | **PASS**: created 51.606, removed 59.606; Room 2 first-attempt success/error 0 at 81.556, no BLOCKED/postponement; physical clearance 0.468 m |
| Eight-second repeat, `confidence-short-2` | **PASS**: created 53.434, removed 61.434; first-attempt success/error 0 at 83.228, no postponement; clearance 0.474 m |
| Eligible removal, `confidence-eligible-1` | **PASS**: removal 116.978 before eligibility 136.968; Room 1 success 131.364; Room 2 third-attempt success 263.068, deadline 314.850 |
| Eligible-removal repeat, `confidence-eligible-2` | **FAIL**: removal 103.998 before eligibility 123.990; Room 1 success 197.416; Room 2 exhausted three attempts at 309.964, before deadline 314.858; alert |
| Persistent obstruction, `confidence-persistent-1` | **PASS**: Room 1 success 202.376; Room 2 failed with alert at 314.892 after deadline 314.808, during cooldown; only two Room 2 attempts ran because next eligibility was 315.968 |
| Removal after terminal failure | Removed after failure, observed at 314.954; duplicate request did not restart it through 339.954; total submissions stayed three |

The late-removal observation uses a cached ROS clock sample; physical service
request/response wall timestamps and the preceding FAILED status establish order.
The failure event itself is at 314.892. In the failed eligible replay, retries
received 61.478 and 30.892 s before cancellation. Fresh route-growth/no-progress
observations caused those cancellations: the last route grew from 9.46 to
20.75 m and still measured 17.69 m at cancellation. PROGRESS observations reset
interrupted BLOCKED windows correctly. Recovery therefore remains **unreliable**
at the 300 s standalone budget. Earlier 600 s diagnostic successes at 268.912
and 365.620 s do not prove the default budget. No budget was increased to obtain
these results. All five final traces have gap-free recorded decision-event
sequences and no slot release before a raw terminal action result.

The saved 311-cell map is classified in
`outputs/recovery-debug-2026-11-25/residual-frontiers-311.{json,png}`. Resolution is
0.050000000745 m, origin (-1.9121053, -2.0496266), yaw zero. The old half-diagonal
clearance mask rejected safe openings; exact circle-to-cell rectangles admit a
0.22 m disk in a 0.45 m opening while rejecting a 0.226 m disk. This restores
47 candidate cells across four clusters without reducing clearance or treating
unknown as free. Of 311 boundary cells, 30 belong to candidate clusters, 179 are
disconnected at the required clearance, 85 lack robot-clear approaches and 17
lack stopping-margin clearance. Single-cell pockets are consistent with raster
artifacts; large edge-connected unknown regions are not proved unreachable.
COMPLETE criteria remain unchanged; rejected goals alone never establish it.

A manual-label replay exposed Nav2's built-in `/goal_pose` relay preempting
exploration. That replay was stopped and marked invalid as autonomous-only
evidence. Managed mission/delivery launches now pass `allow_topic_goals=false`,
remapping only `bt_navigator` to an unpublished topic. RViz/label collection keep
`/goal_pose`; standalone navigation preserves Abdul's topic-goal behaviour.
Native tests configure the actual Jazzy navigator and verify both routes.

A clean replay then ended PARTIAL with 301 frontiers. Its `map -> odom` jumped
2.392 m while nearby odometry travelled 0.081 m. Native replay of raw scans,
scan-time wheel odometry and the static laser mount reproduced the transform;
no map, SLAM transform, ground truth or navigation command was an input. The
accepted ambiguous loop constraint had coarse covariance 6.877/0.798 m², allowed
by the wrapper's 9 m² limit. Karto's native 0.4 m uncertainty gate (squared
internally to 0.16 m²) rejects that constraint while retaining a well-constrained
closure. The recorded-sensor regression fails with the old setting and passes
with the new one; loop closing remains enabled. This is mapper diagnostic
evidence, not a live mission pass.

The final live mission, `fresh-3`, produced its first accepted autonomous goal at
16.818 s and its first success at 23.510 s, without teleoperation or a loaded map.
It ended **TIMEOUT** at 1216.798 s with 415 frontier cells: 36 Nav2 successes,
two aborts/error 103, ten aborts/error 208 and one terminal cancellation at
1216.900 s. STOPPED confirmed quiescence. All three **manual** RViz room labels
validated at 295.290, 425.128 and 475.092 ROS seconds without changing the active
goal UUID. There were no delivery grants/requests; the waiting delivery checker
reported NOT_REACHED. Positive exploration-to-delivery handover remains unverified.

The final 191 frontier clusters contain 177 candidate boundary cells, 155
clearance-disconnected cells, 73 without clear approaches and ten without
stopping-margin clearance. The actual global costmap disconnects the selected
target despite grid reachability; four terminal planner queries returned 208
after Nav2 had performed its normal costmap clears. One other planner path failed
the 0.22 m grid audit and was not executed. Scan-time TF projection found 51
finite hits inside disks SLAM marked free at 0.22 m. The initial TF audit reported
0.847 m but skipped changes under repeated header timestamps; the follow-up below
corrects that incomplete measurement. The uncertainty fix does not establish globally correct mapping;
large unknown regions and sensor/map/costmap disagreement still block completion.
No safety costs or completion criteria were bypassed. One map-to-odom publisher
was observed and the final velocity command was zero.

Evidence is retained under `outputs/recovery-debug-2026-11-25/`:
`final-evidence-summary.json`, per-run invocations/configurations/source hashes,
bags, `summary.json`, `recovery-timeline.csv`, scan/detector/path audits and plots.
`fresh-3/actual-mission-audit.json`, `frontier-classification.{json,png}` and
`terminal-costmap-diagnostic.{json,png}` record the mission failure. Ground truth
was used only for post-run arrival/clearance evaluation. Native mapper replays,
synthetic scans and mocked actions do not count as real Gazebo successes.

The final build passed for five packages. Unittest discovery passed 226 checks
in 120.405 s with no skips and all four integration flags enabled;
colcon/CTest registers **zero tests** across
those packages. See `build-final-recheck.log`, `full-suite-final-recheck.log` and
`colcon-result-final-recheck.log` for actual final results. The browser desktop
is restored after tests. Final cleanup found no test processes or ROS graph
nodes in domains 74, 82, 87, 88, 89, 93, 96, 97 and 98 (`cleanup-audit-final.json`).
Normal launch/view/manual-label/stop commands are in
**Autonomous mission** above. Exact physical diagnostic commands used were:

```bash
python3 simulation/outputs/recovery-debug-2026-11-25/run_trace.py --scenario short --name confidence-short-1 --request-budget-s 300
python3 simulation/outputs/recovery-debug-2026-11-25/run_trace.py --scenario short --name confidence-short-2 --request-budget-s 300
python3 simulation/outputs/recovery-debug-2026-11-25/run_trace.py --scenario eligible --name confidence-eligible-1 --request-budget-s 300
python3 simulation/outputs/recovery-debug-2026-11-25/run_trace.py --scenario eligible --name confidence-eligible-2 --request-budget-s 300
python3 simulation/outputs/recovery-debug-2026-11-25/run_trace.py --scenario persistent --name confidence-persistent-1 --request-budget-s 300 --late-remove-check
```

These retained harnesses refuse existing output names; choose new names for new
runs and stop other simulation launches first. Their standalone readiness grants
are explicitly test fixtures, never evidence of mission handover.


## Focused mapping diagnosis — 26 November 2026

No full mission was rerun. Recorded sensor/odometry inputs and two short live
Room 2 deliveries were used separately. Evidence and exact configuration snapshots
are under `outputs/mapping-diagnosis-2026-11-26/`.

The earlier TF audit missed value changes published under an unchanged header
stamp. Counting value changes and applying both transforms at the same odometry
pose finds **3.77 m and 3.43 m robot corrections** in `fresh-3`, at bag times
898.670 and 949.658 s. Other large origin-translation changes were mostly rotation
about a distant odometry origin; they were not equally large robot displacements.
The earlier 0.847 m figure was incomplete.

A native replay matches all 1,895 TF samples in the first 380 recorded seconds.
There are no accepted loops in that interval; disabling loops gives identical
output. The extended prefix reproduces confidently wrong closures despite the
0.4 uncertainty gate (first false coarse variances 0.0108/0.0024 m², fine response
0.693). Later optimiser results can change exact event timing, so the extended
native replay is a causal control rather than a byte-identical live trace.

| Same recorded input, one factor changed | Accepted loops | Largest current-position correction | Final current-pose error, offline evaluation |
| --- | ---: | ---: | ---: |
| Existing 8 m window | 3 | 3.753 m | 7.060 m |
| Disable loops, diagnostic only | 0 | 0.080 m | 0.240 m |
| Enable heading-aware gate only, rejected | 5 | 3.535 m | 7.000 m |
| Coarse loop window 2 m only, retained | 2 | 0.322 m | 0.027 m |

That diagnostic retained `loop_search_space_dimension=2.0`.
It narrows coarse matching to approximately +/-1 m around the current estimate;
loop closing and the existing uncertainty gate remain enabled. It is not a hard
bound on graph corrections, and larger accumulated drift can remain unreconciled.
A new recorded-input regression fails on the old window with a 3.75 m correction,
then passes while retaining a useful closure. The older regression also passes.
Robot geometry, Nav2 safety, exploration criteria and delivery policy are unchanged.

Ground truth was used only for offline evaluation. Alignment comes from the same
bag at stationary ROS time 2.0 s; the initial transform, input frames and full
SE(2) calculation are recorded in `same-run-alignment.json`. Fatima's unchanged
isolated overlay/spatial-error tools use that translation; the omitted rotation
is bounded to 2.1 micrometres over 20 m. No occupancy-agreement/completeness
calculations were used. Raw laser endpoints transformed with recorded truth lie
about 7 mm from static geometry, while odometry and local SLAM drift accumulate.
The mapper inputs contain only raw scans, scan-time wheel odometry and the static
laser mounting transform. `/odom` and scan-time odometry TF agree within 1e-9
in the checked 1,900 samples, with frames `odom -> base_footprint`.

New real Gazebo checks used fresh maps, real Nav2 and the real progress detector:

| Check | Actual outcome |
| --- | --- |
| Eight-second physical obstruction | PASS: created 49.722 s, removed 57.722 s; Room 2 first-attempt status 4/error 0 and DELIVERED at 80.338 s; physical arrival confirmed, no postponement; minimum trolley clearance 0.445 m |
| Same request without a trolley | PASS: real arrival at 70.656 s, no postponement; no obstacle-clearance value is applicable |

Both use standalone fixture destinations/readiness, not exploration handover.
The oracle accepts eventual Room 2 delivery and checks its raw action result;
it is not the permanent-blockage checker. Event sequences are gap-free and
navigation slots remained reserved until raw terminal results. Live parameter
readback confirms the 2 m window, loop closing enabled, heading gate false and
collision monitor as the sole final velocity publisher.

Remaining local bias is about 0.220 m with the trolley and 0.216 m without it;
the latter odometry error is only 0.009 m. Trolley insertion is not required for
that bias. The recorded long prefix still has about 0.64 m early corridor drift.
The failed eligible-removal recording has zero accepted loop closures and replays
identically with either loop window: this mitigation does not fix that separate
recovery failure. No COMPLETE or successful full handover is claimed.

All five packages built; **227 unittest checks passed with no skips** (125.016 s),
including both native regressions. Colcon/CTest still registers zero tests.
The new fixture is sensor/odometry data, not a saved map. Logs, native controls,
per-run bags, timelines and same-run alignment records are retained. To reproduce
from a sourced container terminal, use fresh output names for new runs:

```bash
diagnosis_dir=simulation/outputs/mapping-diagnosis-2026-11-26
cmake -S simulation/outputs/recovery-debug-2026-11-25/native_mapper_probe -B /tmp/carehome-mapper-probe-build
cmake --build /tmp/carehome-mapper-probe-build -j2
/tmp/carehome-mapper-probe-build/mapper_probe "$diagnosis_dir/fresh3-1000.txt" "$diagnosis_dir/replay-baseline.csv" --ros-args --params-file "$diagnosis_dir/baseline-slam.yaml"
/tmp/carehome-mapper-probe-build/mapper_probe "$diagnosis_dir/fresh3-1000.txt" "$diagnosis_dir/replay-window2.csv" --ros-args --params-file "$diagnosis_dir/baseline-slam.yaml" -p loop_search_space_dimension:=2.0
python3 "$diagnosis_dir/run_trace.py" --scenario short --name new-window2-short --request-budget-s 300
python3 "$diagnosis_dir/run_trace.py" --scenario short --name new-window2-clear --request-budget-s 300 --no-obstacle-control
```

### Local tracking and retry-eligible follow-up — 26 November 2026

Evidence is retained in `outputs/local-tracking-2026-11-26/`. This is a focused
diagnosis on `nur`; the 2 m loop-search window remains a candidate configuration.
The per-scan pose audit uses stationary alignment from the same bag, scan-time
TF interpolation and the -0.032 m planar laser offset. Alternative stationary
anchors differ by under 0.1 µm; truth interpolation and planar body-tilt bounds
are each below 2.6 mm. The existing 11 mm vertical URDF/SDF mounting difference
does not explain the longitudinal error. Ground truth remains offline only.

Native replay reproduces all 362 clear-run TF samples. Small corrections begin
at 16.4 s; error exceeds 2 cm at 32.2 s and 5 cm at 41.4 s. At 41.2 s sequential
matching applies a 4 cm backward correction with longitudinal covariance
0.0328 m² versus lateral 0.0027 m². Graph fusion adds no change. These are map
corrections, not physical jumps. Changing only `distance_variance_penalty` from
0.5 to 0.1 strengthens the odometry prior while retaining scan matching and loops.

| Recorded input, offline evaluation | Previous weight 0.5 | Candidate weight 0.1 |
| --- | ---: | ---: |
| Clear delivery, maximum base error | 0.248 m | 0.054 m |
| Long exploration prefix, RMS / maximum error | 0.495 / 0.643 m | 0.241 / 0.324 m |
| Long prefix, accepted loop closures | 2 | 2 |
| Failed recovery recording, maximum error | 0.240 m | 0.209 m |

The new native corridor regression failed at 0.248 m before the change, then
passed. Historical loop-window tests retain the old distance weight in their
negative control so they still isolate the spatial window; the combined current
configuration is checked separately. No scan matching was disabled.

| New real Gazebo check | Actual result |
| --- | --- |
| Clear Room 2 | SUCCEEDED/error 0 and physical arrival at 73.128 s; no postponement; final offline pose error 0.120 m |
| Physical eight-second trolley | Present 52.286–60.286 s; real arrival at 81.938 s; no postponement; minimum physical clearance 0.467 m; final pose error 0.105 m |
| Retry-eligible removal | Removed 111.992 s, before eligibility 131.984 s and admission deadline 316.164 s; Room 1 delivered 122.290 s; Room 2 delivered on attempt 3 at 250.196 s after two postponements; minimum clearance 0.531 m |

These use real scans, detector output and Nav2 results, with explicitly marked
standalone fixture destinations/readiness. They do not establish handover or
consistent recovery. Gap-free bag events are authoritative; the eligible run's
live observer missed some feedback events. Terminal results preceded slot release.
Physical-service times are the observer's last received simulation clock;
synchronous removal calls took about 0.265 wall seconds. Request/response wall
brackets are retained in `physical-removal-timing.json`; these are not exact
physics deletion ticks. The roughly 20 s pre-eligibility margin is unaffected.

In the older failed recovery, late retries have only about 3–5 cm pose error.
Fresh rays temporarily remove the trolley footprint from the navigation costmap
around 150–170 s; historical SLAM occupancy returns after the sensor leaves view.
Offline known-free room connectivity exists at 170 s and is absent by 198 s.
Unknown-space detours then grow from approximately 7 m to 11 m and 21 m, producing
fresh route-growth/no-progress evidence and cancellation. Local bias is not
established as that failure's cause: reconstructing maps from the identical
recovery scans at both distance weights retains 14 occupied cells across the
central doorway strip. Persisting expired free evidence would
violate the safety contract; that behavior has not been introduced.

The first full suite exposed a SIGTERM race in the existing mapping verifier:
raising inside `rclpy`'s native message-taking call became a binding error. Its
handler now records the signal and raises at the next Python spin boundary,
preserving explicit zero velocity before shutdown. The original failing log is
retained; the interruption assertions are unchanged.
Three consecutive real interruption reruns passed, followed by **228 passing
unittest checks, no skips** (131.444 s). Colcon/CTest still registers zero tests
across the five packages. Four affected packages built in 7.58 s from `ros2_ws`;
the first build invoked at repository root found duplicate packages in the
isolated review checkouts and is retained as a failed invocation.

Exactly one fresh autonomous mission then ran with both candidates. Gap-free
live observer events contain **45 real Nav2 status 4/error 0 results**, followed
by **FAILED at 1045.294 s**: `map/TF footprint did not reconcile within 5 s`.
It retained **166 frontier cells**, accepted all three manual RViz room labels
without changing the active action UUID, and granted delivery zero times. The
last exploration result was terminal at 1039.378 s; final ownership was quiescent.
No post-handover delivery was attempted. The final saved grid contains 93.380 m²
known cells, including 85.018 m² free; 23.120 m² is unknown within its extent.
Those areas are not an environment-coverage percentage.

The final 0.22 m disk intersects **14 occupied cells, zero unknown cells**;
nearest mapped obstacle clearance is 0.125 m. The initially certified plan
endpoint was `(7.478, 5.308)`; later plan endpoints shifted by 0.300 m, matching
NavFn's configured tolerance. Final position was 0.374 m from the initial
endpoint. The exploration margin accounts for the controller's 0.20 m tolerance
but omits NavFn's 0.30 m endpoint allowance. This is a remaining contract gap;
Nav2 configuration and delivery behavior have not been changed. Separating map
updates, tracking bias and new obstacle visibility still requires late raw data.

From the unsafe actual pose there is no certified safe component. An explicitly
offline reference inside the existing safe component still yields 51 survey
goals: 116 frontier cells have candidate approaches, 36 lack a robot-clear
approach and 14 lack stopping-margin clearance. These reference coordinates never
replace localisation or enter navigation. Rejected goals do not establish COMPLETE.

**Recording limitation:** an audit opened the active SQLite bag and blocked its
writer, which aborted with `database is locked` at about 406 s. The original bag
and observer evidence are preserved, with a separate archive and
`evidence-limitations.json`. Bag-derived `actual-mission-audit.json`,
`observed-area.json` and `fresh-final-audit/` cover only that prefix, despite their
filenames. The later outcome and final areas above come from the independent
observer and saved snapshots. Late raw scans/TF/truth/velocity history are
unavailable; no final physical-clearance or full-run pose-correction claim is made.
The valid prefix has maximum offline pose error 0.257 m and largest measured
current-position correction 0.0174 m. New offline audits reject an active recorder;
the diagnostic observer now stops verification if its recorder exits. Guard
regressions use synthetic process signatures and are not navigation evidence.
The next short diagnostic should isolate planner endpoint fallback and changing
map clearance with a complete recording before any further mission or margin change.

Reproduce from a sourced container terminal, using new output names:

```bash
cd /workspaces/Robot-carehome
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
diagnosis_dir=simulation/outputs/local-tracking-2026-11-26
python3 -m unittest tests.test_karto_loop_closure -v
RUN_MAPPING_INTEGRATION=1 python3 -m unittest tests.test_mapping_runtime -v
python3 "$diagnosis_dir/run_trace.py" --scenario short --name repeat-clear --no-obstacle-control --request-budget-s 300
python3 "$diagnosis_dir/run_trace.py" --scenario short --name repeat-eight-seconds --request-budget-s 300
python3 "$diagnosis_dir/run_trace.py" --scenario eligible --name repeat-eligible --request-budget-s 300
# Offline only, after the recorder has stopped:
python3 "$diagnosis_dir/dense_pose_audit.py" "$diagnosis_dir/repeat-clear" "$diagnosis_dir/repeat-clear-audit"
# Fresh mission/view; supply new manual labels for this map session:
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 "$diagnosis_dir/mission_runtime_observer.py" --run-name repeat-fresh --output-dir "$diagnosis_dir/repeat-fresh" --destinations-file "$diagnosis_dir/repeat-fresh/manual-destinations.json" --wall-timeout 1800
```

### Returned-endpoint clearance — 26 November 2026

Evidence and commands are retained in `outputs/endpoint-clearance-2026-11-26/`.
Installed Nav2 is 1.3.14. Its [NavFn implementation](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_navfn_planner/src/navfn_planner.cpp)
searches near an unavailable requested point; the controller follows the returned
endpoint. The configured planner allowance is 0.30 m, controller XY tolerance
0.20 m, robot radius 0.11 m and exploration clearance 0.22 m. Checking only the
requested point's 0.42 m disk cannot certify a different returned endpoint.
The earlier 45-goal mission's cause remains unconfirmed because its late raw data
are missing; this follow-up does not retroactively establish that cause.

In a short real Gazebo case, a physically inserted trolley produced lethal
sensor observations. NavFn returned `(0.425, -0.025)` for requested
`(0.625, -0.025)`: a 0.20 m shift. There were zero map-to-odom value changes.
The clear control goal returned real status 4/error 0, stopping 0.197 m from its
target. The guarded unsafe request returned status 6 and created **no FollowPath
goal**. These are navigation checks, not delivery handover. No unsafe control
path was executed and no synthetic scan/action success was used.

The focused fix uses an exploration-only BT to validate each returned endpoint
at **0.22 m + actual controller tolerance**, and the swept remaining path/current
disk at 0.22 m, in both SLAM and the current master costmap. Exact cell rectangles,
origins and yaw are respected; unknown remains unsafe. Full service snapshots
avoid missing incremental costmap updates or validating against an old topic
publication. Checks rerun after pose/map changes and abort to the existing bounded
exploration policy. Generic exploration recovery motions cannot bypass the guard.
Delivery's default BT, NavFn allowance and shared safety parameters are unchanged
in baseline/adaptive modes; the shared YAML adds only plugin registration.
Changing NavFn tolerance to zero would remove fallback reachability, while merely
adding 0.30 m would reject some safe shifted endpoints without validating execution.

The routing regression first failed on the unguarded default BT. Native tests
cover safe shifted endpoints, exact swept segments, unknown cells, rotated grids,
robot-only TF corrections, unpublished costmap changes and frame/future-stamp
faults. Development checks also exposed pose-dependent caching, incomplete
costmap subscriptions and a service-response lifetime crash; all were corrected
before the fresh run and their failed logs remain. Early short preflights could
not certify their chosen control points or waited for stationary SLAM changes;
the final reproduction selects live-map controls and inspects actual sensor costs.
The corrected short recording has complete required topic/event coverage.
**232 unittest checks passed, no skips** (135.288 s); colcon registers zero tests.

Exactly one new fresh-map mission ran without teleoperation. Its actual outcome
was **PARTIAL at 902.304 s**, with 24 real goal successes, 72 guard aborts and two
bounded cancellations. All 98 navigation goals were serialized; raw terminal
results preceded release. There were 182 residual frontier cells: an offline
survey still finds approaches for 110 cells, 67 lack stopping-margin clearance,
and five lack a robot-clear approach. This is not COMPLETE or proof that all
remaining areas are unreachable. Delivery grants: **zero**. One Room 1 label was
entered manually through RViz without changing the active goal UUID; the other
labels were not completed. No delivery handover was attempted under PARTIAL.

All 2,005 recorded endpoint verdicts reproduce offline against their recorded
grids, with no missing snapshots/mismatches. In this fresh run all 72 rejections
were **unshifted** endpoints accepted by SLAM but rejected by occupied master
cells; 15 followed earlier acceptance. SLAM obstacle distances were 0.425–0.476 m,
while master distances were 0.295–0.419 m. Some blocked cell centres coincide with
SLAM occupancy and others do not; raster resampling, live observations and retained
obstacle evidence need separate diagnosis. NavFn fallback is not established as
the cause of this run's PARTIAL outcome. No clearance or retry budget was relaxed.

The final grid contains 104.693 m² known cells, including 97.015 m² free;
15.908 m² remains unknown within its extent. These are observed-grid areas,
not environment-coverage percentages. Offline same-run pose error reached
0.248 m; largest measured current-position correction was 0.0238 m. The 2 m
loop-search window remains a candidate, not generally validated. Historical
SLAM trolley persistence remains outstanding despite the earlier single
successful removal trial.

The recorder exited normally; integrity, required sensor/action coverage,
timestamps, guard snapshots and gap-free mission events were checked **after
recording stopped**. The initial strict audit flagged an idle command topic:
its last output was zero at 884.364 s, all later upstream commands were zero,
and 3,179 offline truth samples show zero subsequent translation through 992.430 s.
That verified quiet stream is documented rather than treated as a lost recording.
Requested delivery status/blockage and collision-monitor state topics emitted no
messages; local costmap updates were absent because it publishes full grids.
All test processes and ROS test domains were empty after teardown.

From a sourced container shell, use new run names and analyse only stopped bags:

```bash
cd /workspaces/Robot-carehome
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
diagnosis_dir=simulation/outputs/endpoint-clearance-2026-11-26
python3 -m unittest tests.test_exploration_path_guard -v
python3 "$diagnosis_dir/short_reproduction.py" --name endpoint-control-new
# After the command returns and its recorder exits:
python3 "$diagnosis_dir/verify_recording.py" "$diagnosis_dir/endpoint-control-new"
python3 "$diagnosis_dir/audit_short.py" "$diagnosis_dir/endpoint-control-new"
# Integrated mission and RViz; room labels are new manual input per map session:
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 ros2 launch carehome_navigation mission.launch.py world:=care_home gui:=false rviz:=true destinations_file:=/workspaces/Robot-carehome/simulation/outputs/new-manual-destinations.json
```

The subsequent costmap diagnosis is retained in
`outputs/costmap-disagreement-2026-11-26/`. Source inclusion was checked against
the patch/archive, and `carehome_navigation` built from an isolated source export
with no ignored outputs. Its installed BT, plugin, mission launch and focused
tests worked using the existing built dependency underlay. No navigation assets
depend on files in `outputs`; that directory holds diagnostic inputs/evidence.

Across the 72 rejected disks, raw master data contain **232 lethal-cell
occurrences and six unknown occurrences** (some repeat across goals). Inflation
costs 1–253, including 253 inscribed, are ignored by the guard. There is no evidence
of double-counting the footprint: 0.22 m includes robot size; the endpoint adds
the actual 0.20 m stopping allowance once. Both grids use `map` with independent
origins; map age was at most 0.930 s and TF age 0.032 s. Snapshot receipt is not
an obstacle observation timestamp or proof of the map version consumed by a layer.

Of the lethal occurrences, 102 sample occupied SLAM cells in the master's
different raster, 92 have a same-cell recorded scan hit within one second, and
38 have older hits (latest matching hit up to 607.126 s old). These matches are
offline compatibility evidence using timestamp-interpolated sensor TF, not
per-layer provenance: the original bag has no individual layer grids.

Short isolated **recorded-input Nav2 layer tests**, not new Gazebo missions,
reproduce static resampling (check 327), a current scan hit (146), and retained
old hits (2005). In 327 the SLAM disk clears 0.42 m but a resampled lethal cell
is 0.412 m away. Invalid scans do not clear old marks. A synthetic valid no-return
control clears 146; it does **not** restore 2005's clearance: remaining marks lie
beyond the configured 2.4 m clearing range, with marking allowed to 2.5 m.
Do not expire or erase them solely because SLAM currently calls those cells free.
Historical physical trolley-removal reliability remains unverified here.

The guard and all runtime settings are retained unchanged. Focused regressions
now protect raw-cost meanings and the recorded raster-offset case. Diagnostics
also exposed a standalone costmap teardown crash in callback-group destruction.
A test-only plugin-library lifetime correction fixes that shutdown; tests now
check the direct child exit rather than only the `ros2 run` wrapper. Earlier
failed setup/teardown runs are retained. No mission preload/environment changed.
The affected seven checks and full **232-test suite passed with zero skips**;
all integration opt-ins were enabled (full suite: 104.440 s). The source-only
navigation build passed with an existing deprecated-QoS API warning; it used
built dependency packages from the working container rather than rebuilding them.
No additional production safety/configuration change is justified by these
results, and no new Gazebo/full-mission or physical-removal success is claimed.

From the sourced container shell, with a new output name:

```bash
d=simulation/outputs/costmap-disagreement-2026-11-26
python3 "$d/audit_disagreement.py" simulation/outputs/endpoint-clearance-2026-11-26/fresh-guard-1 "$d/recheck-analysis-new"
python3 "$d/reproduce_layers.py" --name layer-recheck-new
RUN_COSTMAP_INTEGRATION=1 python3 -m unittest tests.test_costmap_no_returns tests.test_exploration_path_guard -v
```

Analyse only stopped recordings. Synthetic controls in this diagnostic do not
establish physical recovery, exploration completion or delivery handover.

### Dual-grid frontier selection — 26 November 2026

`outputs/frontier-selection-2026-11-26/` retains inputs, commands, configurations,
source versions and results. Selection previously used SLAM alone and one pose
per frontier cluster. It now checks 0.22 m connectivity/current footprint and the
0.42 m endpoint disk in both grids, using complete asynchronous master snapshots.
It retains up to three safe stand-offs per cluster. Unchanged attempted poses are
deferred; nearby feasibility changes permit reconsideration after the same-pose
15 s cooldown, within the unchanged three-attempt/world-bin cap. All-blocked views
wait boundedly, then report PARTIAL with raw frontiers retained. The execution
guard, robot, Nav2/safety configuration and mission budgets are unchanged.

Offline replay finds safe alternatives for **70/72** recorded rejection cases.
Checks **955 and 1558** have no jointly reachable stand-off for their associated
current frontier. This is grid feasibility, not Nav2 arrival evidence. Three
recorded cases are portable source fixtures under `tests/fixtures/`; the tests
do not need ignored recordings.

Exactly one new fresh-map Gazebo trial ran without teleoperation. Actual outcome:
**TIMEOUT at ROS 1216.672 s**, after the existing 1200 s exploration budget.
There were **74 real successes, 58 aborts and two cancellations**, across 134
serialized goals. All 29,087 retained candidate endpoints recheck against their
recorded grids; none fail clearance. There were five repeated pose submissions
with changed evidence, zero identical pose/evidence repeats, at most three
submissions per world bin, and 25 stable frontier signatures with multiple
distinct selected poses. These signatures are not persistent semantic identities.

The guard rejected 57 endpoints whose requested clearance changed after selection
(56 master, one SLAM) and one path connection. None shifted endpoints; 40 endpoint
rejections followed earlier acceptance. Rejection delays were 0.208–34.220 s
(median 2.276 s). Independent execution checks remain necessary. All 2,255 endpoint
verdicts reproduce with no missing grids or mismatches. An optional initial audit
was stopped for slow NumPy-scalar validation; the equivalent signed-byte rerun
passed, and both attempts remain logged.

**92 frontiers remained**; 31 belonged to clusters with retained dual-grid-safe
approaches at the last survey. Work remained when time expired. Final observed
area was 106.535 m² known, including 98.713 m² free; 12.965 m² was unknown within
the grid extent. These are not environment-coverage percentages. No manual room
labels, readiness grants or deliveries occurred. All required recording topics,
timestamps, snapshots and gap-free events were verified after recorder shutdown.
Requested zero-emission topics are listed explicitly in `recording-audit.json`.

A float32-resolution/double-origin fingerprint edge case was found during the
trial. Its executed implementation is preserved separately. After teardown,
fingerprint-only coordinate normalization fixed patterned rolling-grid regressions;
safety geometry still uses exact original data. Offline rechecking all 134 actual
submissions with the corrected fingerprints still finds zero unchanged repeats.
No second fresh trial was run: this final precision correction has regression and
recorded-input evidence, not new live-policy evidence. The final suite passed
**245 tests, zero skips** (108.408 s); colcon registers **zero tests**.

Retry evidence is local; a distant route change alone may leave a pose deferred.
Historical obstacle persistence remains separate: 34/38 older blocking-cell
occurrences were outside current clearing range; four had compatible fresh ray
geometry without proof of original layer consumption. No cells expire by age.
The 2 m loop window remains a candidate, not generally validated.

Inside the sourced container, use fresh output names:

```bash
cd /workspaces/Robot-carehome
(cd ros2_ws && colcon build --base-paths src --packages-select carehome_navigation)
source ros2_ws/install/setup.bash
RUN_COSTMAP_INTEGRATION=1 python3 -m unittest tests.test_frontier_selection tests.test_selection_snapshot tests.test_exploration_path_guard tests.test_costmap_no_returns -v
d=simulation/outputs/frontier-selection-2026-11-26
python3 "$d/replay_selection.py" simulation/outputs/endpoint-clearance-2026-11-26/fresh-guard-1 "$d/recheck-alternatives-new.json"
# Fresh mission + RViz + protected recording; room labels remain manual:
DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 python3 "$d/mission_runtime_observer.py" --run-name fresh-dual-new --output-dir "$PWD/$d/fresh-dual-new" --destinations-file "$PWD/$d/fresh-dual-new/manual-destinations.json" --terminal-hold-s 20 --wall-timeout 1800
# Only after recorder teardown:
python3 "$d/verify_mission_recording.py" "$d/fresh-dual-new"
python3 "$d/audit_selection_run.py" "$d/fresh-dual-new"
```


### Mapping recordings available for Fatima — 30 November 2026

These stopped recordings can be evaluated now; delivery integration is not a
prerequisite. Paths below are under `simulation/outputs/` and are local evidence,
not committed datasets. All are fresh sensor-only autonomous exploration with
unchanged TurtleBot3 and no ground-truth navigation. Room labels, where present,
are manual semantic input.

| Recording (`fresh-mission-1/bag`) | Actual outcome | Same-run alignment / audit |
| --- | --- | --- |
| `manager-reassessment-mission-2026-11-29` (SQLite) | TIMEOUT 1216.342 s; 48 successes, 51 aborts, one cancellation; no handover | `readiness-history-analysis-2026-11-29/pose-accuracy.json` and `processed-pose-consistency.json`; reference 8 s |
| `native-freshness-2026-11-30` (MCAP) | PARTIAL 507.444 s; 18 successes, 24 aborts; native geometry timeout; no handover | `geometry-timeout-2026-11-30/native-freshness-2026-11-30-alignment.json`; `native-freshness-2026-11-30/readiness-audit.json` |
| `stability-exploration-fixes-2026-11-30` (MCAP, startup negative case) | FAILED 23.856 s; two aborts; no labels or handover | `geometry-timeout-2026-11-30/stability-exploration-fixes-2026-11-30-alignment.json` |

Each run retains `slam.yaml`, `nav2_params.yaml`, recording coverage and source/
installation identity. All three have identical SLAM/Nav2 configuration hashes:
`20c0f5962143…` / `72104147134a…`; 0.05 m SLAM, 2 m loop window (candidate, not
generally validated), 0.1 distance-variance penalty, 0.22 m execution clearance,
0.32 m exploration planning reserve. Manager/selection revisions differ, so these
are not a controlled parameter ablation. Room 1 entrance labels do not establish
that its deeper interior was explored. Keep failed runs and unknown inventory.

Align offline with each bag's own frozen startup SE(2), not a later fitted pose:
`world_from_map ≈ (-3.100142774, -4, -1.03109e-7 rad)` here, independently measured
at 8 s in each run. Header-time interpolation and the base/model XY-offset
convention are recorded in the alignment JSONs; do not apply the laser offset to
the base pose. Ground truth is evaluation-only. Retain TF revisions/scan stamps,
project grids in world coordinates, and report unknown/zero-availability cases
separately. Use corrected projection tools in an isolated evaluation checkout;
older indexing-defect aggregate metrics are not evidence. Those runs did not complete handover or delivery; this handoff does not assign
experiment/report work.

For terminal-time comparisons, select `/map` from the bag at/before the recorded
`exploration_finished` event; exported final snapshots can include stationary
post-terminal updates. Bag header time, receipt time and map origin/resolution
must remain explicit. The per-run `*-map.json` files provide occupancy snapshots
for tools that do not ingest MCAP; record the chosen snapshot timestamp.


### Temporary-evidence retry component — 30 November 2026

The corrected short Gazebo/Nav2 check used a guarded sensing turn at a currently
observed pose. An explicitly injected authority-only odometry withholding fault
produced `EVIDENCE_UNAVAILABLE` at ROS15.122s. The matching Nav2 abort released the
slot at15.144s; the existing15s cooldown held, fresh native preflight admitted the
retry at30.172s, and real Nav2 succeeded at32.534s. A live endpoint-clearance
negative remained memoized through repeated checks: native work stayed3 and
navigation attempts stayed2. Maximum simultaneous active goals was1; native
epoch/remaining0.5m and the3-per-pose/240-total caps were not renewed. The controlled
candidate identity was retained while live sensing changed its fingerprint; fresh
preflight still checked current grids. This is component/fault-injection evidence,
not an exploration-to-delivery demonstration. Launch/recorder exited0.

Reproduce once from a sourced Jazzy container, with other simulations stopped:

```bash
python3 simulation/verify_evidence_retry.py --output-dir simulation/outputs/evidence-retry-new
```

Existing autonomous mapping recordings are also packaged as the83MB
`outputs/failure-classification-live-2026-11-30/fatima-mapping-handoff-2026-11-30.zip`:
four verified mapping-only MCAP exports with same-run alignment/configuration,
terminal-time map snapshots, original outcomes and checksums. They omit Nav2
costmaps/controller diagnostics and cannot replace full navigation recordings.
These ignored local files are **not available through GitHub**. Upload the bundle
to a Drive folder shared with Fatima; no upload/shared URL has been established.

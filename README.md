# Adaptive Care-Home Delivery Robot

A University of Birmingham Intelligent Robotics group project, built with
ROS 2 Jazzy, Gazebo Harmonic, Nav2 and SLAM Toolbox.

## Demonstration Video

[![Watch the final mission_02 demonstration: labelled occupancy map and three verified room arrivals](experiments/final_missions/2026-12-06-nur/demo/presentation-demo-v2-thumbnail.png)](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing)

[**Watch the final demonstration — 2 minutes 55 seconds**](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing)

Genuine **mission_02** footage, recorded on the frozen `experiments-final` tag at commit [`993d4d345f67cdfec36c7ea147eedd452080e2bc`](https://github.com/aahana184/Delivery-robot-in-a-care-home/commit/993d4d345f67cdfec36c7ea147eedd452080e2bc). The 1080p edit shows autonomous exploration, observed-map room labelling, confirmed handover and **3/3 physical room arrivals** with the custom delivery robot.

This successful demonstration is one of the five official attempts. The official full-mission success rate remains **2/5 (40%)**, with all three failures retained. Supplementary mission_06 is reported separately.

## Final autonomous mission evidence

[Final frozen-configuration mission results](experiments/final_missions/2026-12-06-nur/README.md): five official attempts, **2/5 full successes (40%)**, plus a separately reported successful supplementary mission_06. Includes failed trials, actual labels, map extracts, configuration provenance, checksums and reproduction instructions. Raw recordings are external; see [Fatima's shared evaluation bundle and media availability](experiments/final_missions/2026-12-06-nur/RAW_RECORDINGS.md).

## Summary

A simulated robot delivers items to three resident rooms in a small care home
with a nurse station and a kitchen. It starts every run with no map: SLAM
Toolbox builds the map from the LiDAR and wheel odometry as the robot moves and
also gives the robot's position (no saved map, no map server, no AMCL). In a
full mission the robot explores by itself until it has a route to every
labelled room, then hands navigation over to a task manager that serves the
delivery requests. The robot is our own model from the proposal (0.60 × 0.50 m,
1.10 m tall, differential drive, 360° LiDAR with an 8 m range); the TurtleBot3
Burger used earlier (3.5 m LiDAR) can still be selected with
`robot:=turtlebot3_burger`. The research question is
whether an adaptive task manager delivers better than a fixed-order controller
that relies on Nav2 retries. When a room is blocked, the `adaptive` policy puts
that request aside, serves another room and tries again later; `fixed_order`
keeps retrying the request at the head of its order until its attempts run out.
The two are compared in matched Gazebo pairs on delivery success rate,
completion time and the delay of urgent requests.

Out of scope: barcode sorting, allergy checks, wristband checks, medication
compartment control and clinical use.

## What is autonomous and what is manual

Autonomous:

- **Mapping and localisation.** SLAM Toolbox, from an empty map in every run.
- **Exploration.** The robot picks frontier goals on the live map, corridor
  goals first: goals behind a door too narrow for its stopping disc wait, and it
  looks into those rooms from the corridor side of the door first. It decides
  itself when delivery may start: when every labelled room has a checked free
  route (`READY_FOR_DELIVERY_WITH_RESIDUALS`). Unexplored space may remain.
- **Navigation and safety.** Nav2 plans and drives; the collision monitor is the
  last stage before `/cmd_vel`.
- **Delivery decisions.** The task manager picks, cancels, postpones and retries
  requests; the blockage detector judges progress from Nav2 feedback.

Manual or scripted:

- **Room names.** During exploration an operator marks each room in RViz with
  `label_destination`; in the official final missions an AI agent operator chose
  the poses from the live map and sent them through the same tool. There is no
  automatic room recognition.
- **Paired experiments skip exploration.** They use fixed room coordinates from
  a test fixture (`ros2_ws/src/carehome_navigation/config/carehome_destinations.json`)
  on a fresh SLAM map, and the runner grants delivery readiness itself.
- **Order of requests.** The live system has no path-length estimate, so path
  costs are UNKNOWN. Both controllers therefore order requests by priority, then
  creation time, then request ID. The scheduling core can also use known path
  costs; only the mocks supply them.
- **People and trolleys.** The S2 people are moved by a script. They have no
  collision shape, and a person stops and waits while the robot is just ahead of
  them. The S3 trolley is removed by the request sender at the time set in the
  scenario file. Requests come from scenario files or are sent by hand.

## Quick start

You need Docker. The image is Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic
(multi-architecture; the team ran it natively on Apple Silicon). Give the
container about 4 GB of RAM. With 4 GB, build with one job and do not run a
simulation while building, or the compiler can run out of memory. Docker also needs free
disk space for the image, the build folders and the SLAM Toolbox source; when
Docker's disk is full, package installs fail.

### Plain Docker (the route the team uses)

On the host, from the repository root. These are the settings from
[`.devcontainer/devcontainer.json`](.devcontainer/devcontainer.json), plus
`ROS_LOG_DIR`, which keeps ROS logs on the bind mount instead of the container's
own disk:

```bash
docker build -f .devcontainer/Dockerfile -t carehome-dev:local .
docker run -d --init --name carehome-dev \
  -v "$PWD":/workspaces/Robot-carehome -p 127.0.0.1:6080:6080 \
  -e ROS_DOMAIN_ID=74 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e DISPLAY=:99 -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb \
  -e ROS_LOG_DIR=/workspaces/Robot-carehome/ros2_ws/log/ros \
  carehome-dev:local sleep infinity
docker exec -it carehome-dev bash     # later: docker start carehome-dev first
```

On Docker Desktop for macOS, which the team uses, the container user can write
to the mounted repository. On a Linux host it cannot unless the host user has the same user ID
as the image's `ros` user (1001): builds then fail with "Permission denied".
There, use the Dev Containers route below, which maps the IDs for you, or
build the image so that `ros` has your user ID.

Inside the container (the repository is at `/workspaces/Robot-carehome`):

```bash
bash .devcontainer/desktop.sh   # browser desktop: http://localhost:6080/vnc.html?autoconnect=true&resize=scale
source /opt/ros/jazzy/setup.bash
cd /workspaces/Robot-carehome/ros2_ws
slam_src="$(python3 ../.devcontainer/prepare_slam.py)"   # SLAM Toolbox 2.8.5 plus our patches
# First time only: build dependencies of the patched SLAM Toolbox
sudo apt-get update && rosdep update --rosdistro jazzy
rosdep install --from-paths src "$slam_src" --ignore-src --rosdistro jazzy \
  --dependency-types build --dependency-types buildtool --dependency-types exec -y
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src "$slam_src" \
  --executor sequential --symlink-install \
  --packages-up-to carehome_task_manager carehome_simulation carehome_navigation \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash && cd ..
```

`prepare_slam.py` downloads the pinned SLAM Toolbox source once, checks its
checksum and applies the patches in `third_party/patches/`. The colcon arguments
are those of [`.devcontainer/setup.sh`](.devcontainer/setup.sh), which does the
same steps with two build jobs. New shells source the built workspace
automatically. A first check is
`ros2 launch carehome_simulation simulation.launch.py world:=care_home gui:=true`.

Tip: in the software-rendered container, a full stack started with `gui:=true`
can stop Nav2 from coming up. Start headless (`gui:=false`) with `GZ_PARTITION`
set, then open the Gazebo window from a second shell with the same
`GZ_PARTITION` using `gz sim -g`.

### VS Code Dev Containers (alternative)

With the Dev Containers extension, open the folder and run **Dev Containers:
Reopen in Container**. This builds the same image, runs `.devcontainer/setup.sh`
on creation and starts the browser desktop on each start.

### Tests

Run `python3 -m unittest discover -s tests` on the host or in the container.
Outside the ROS container about 70 tests skip, because they need the built Jazzy
workspace or are opt-in. On 5 December 2026, on a Mac with Python 3.13, 746
tests ran, 72 were skipped and the rest passed. In the container,
`bash .devcontainer/verify.sh` also runs the colcon tests and a ROS smoke test
with a mock Nav2 server.

## Scenarios

Each scenario is one JSON file in
[`ros2_ws/src/carehome_task_manager/config/scenarios/`](ros2_ws/src/carehome_task_manager/config/scenarios/).
Each is run as a pair: one `fixed_order` leg and one `adaptive` leg with the same
seed, world, robot and requests, a 900 s request deadline, at most three attempts
per request and the same 180 s limit per attempt.

| Scenario | World | What it tests | Wall time per pair |
| --- | --- | --- | --- |
| `s1` | `care_home` | Clear building; three requests (Room 2 urgent, Room 1, Room 3). Both controllers should behave the same. | 476 s |
| `s2` | `care_home_people` | Two people walk the corridor. Short blocks should not cause reordering. | 617 s |
| `s3` | `care_home_blocked` | Trolley in the Room 2 doorway, removed 180 s after the grant (temporary blockage). | 739 s |
| `s3_60`, `s3_300` | `care_home_blocked` | S3 with the trolley removed after 60 s or 300 s. | 777 s, 1411 s (6 Dec) |
| `s4` | `care_home_blocked` | Urgent Room 2 blocked for the whole run. | 1093 s |
| `s5` | `care_home` | Urgent Room 2 request arrives 30 s in. A control: both should pick the same order. | 390 s |
| `s6` | `care_home_all_blocked` | All three doorways blocked; nothing can be delivered. | 1272 s |
| `s7` | `care_home_blocked` | Urgent Room 1 request sent at 30 s while the robot is already committed to the blocked, lower-priority Room 2. Designed so that adaptive can shorten the urgent delay. | 1318 s (6 Dec) |

Wall times are for one pair each (seed 1): S1 to S6 measured on 5 December 2026;
`s3_60`, `s3_300` and `s7` on 6 December 2026, from the final batch records (kept
outside Git), when the same computer ran slower (S1 took 747 s that day). The
final batch, nine scenarios for five seeds, took about 13 hours. S3 removes the trolley at 180 s, which is also the attempt limit;
`s3_60` and `s3_300` show whether the S3 result depends on that one point.
Details are in [experiments/README.md](experiments/README.md#scenarios).

## Reproduce the results

Inside the container, with the workspace built:

```bash
git status --short           # must print nothing
git tag results-2026-12-06   # any name; it marks the code you report
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair \
  --scenario s1 s2 s3 s4 s5 s6 s7 s3_60 s3_300 --seeds 1-5
python3 -m experiments.metrics --input experiments/outputs --output experiments/results
python3 -m experiments.plot_results --metrics experiments/results \
  --outputs experiments/outputs --figures experiments/results/figures
```

- **Clean checkout.** The runner refuses to start when the checkout has
  uncommitted changes, so every run manifest names the code that ran. Files Git
  ignores do not count.
- **Empty outputs.** Start from an empty `experiments/outputs/`: the metrics
  read every pair folder there, so move older runs out of the repository first.
- **Batch order.** Every scenario for seed 1, then for seed 2, and so on. A
  failed pair does not stop the batch; the command exits with status 1 at the
  end if any pair failed.
- **Where things go.** Each pair is in `experiments/outputs/pair-<id>/` (event
  logs, manifests and launch logs of both legs) and the batch record in
  `experiments/outputs/batch-<id>.jsonl`. The CSV files go to
  `experiments/results/` and the figures to `experiments/results/figures/`.
- **Keep what you report.** `experiments/outputs/` and `experiments/results/`
  are ignored by Git. Copy the final files into a tracked folder, add a short
  README there with the exact commands, then commit it. Do this after the batch:
  new files make the runner refuse the next batch until they are committed.

  ```bash
  dest=experiments/reported/$(date +%F)
  mkdir -p "$dest" && cp -r experiments/results/*.csv experiments/results/figures "$dest"/
  cp experiments/outputs/batch-*.jsonl "$dest"/ && git rev-parse HEAD > "$dest"/commit.txt
  ```

Without ROS, `python3 -m experiments.run_pair --scenario s7` runs a
deterministic mock pair of any scenario. It checks the policies and the
metrics; it is not Gazebo evidence.

## What we built and what we reused

| Component | Stock or ours | What it does | Where |
| --- | --- | --- | --- |
| ROS 2 Jazzy, Gazebo Harmonic, ros_gz bridge | Stock | Middleware, simulator, topic bridge | `.devcontainer/Dockerfile`, `carehome_simulation/config/bridge.yaml` |
| SLAM Toolbox 2.8.5 | Stock, two small patches of ours | Builds the map from an empty start; owns `map -> odom`. The patches let LiDAR no-return rays clear free space and accept a three-scan start-up batch while the robot stands still. | `third_party/patches/`, `.devcontainer/prepare_slam.py`, `carehome_simulation/config/slam.yaml` |
| Nav2: NavFn planner, Regulated Pure Pursuit controller, recovery behaviours, velocity smoother, collision monitor, BT navigator | Stock, tuned | Plans and drives. Delivery goals use Nav2's stock Jazzy behaviour tree (or the look-first tree below). Our `nav2_bringup.py` starts the Nav2 nodes once they all respond. | `carehome_navigation/config/nav2_params.yaml`, `config/robots/carehome_delivery_robot.yaml` |
| `LiveObstacleLayer` costmap layer | Ours (C++) | Lets fresh LiDAR rays clear old SLAM obstacles in the global costmap. Used in every run. | `carehome_navigation/src/live_obstacle_layer.cpp` |
| Transition controller, exploration BT plugins and path-check node | Ours (C++) | Clearance checks for exploration goals and a short checked start manoeuvre. Every navigation launch loads them, but only exploration uses them; the paired delivery runs do not. | `carehome_navigation/src/` |
| Frontier exploration, readiness check, mission controller, room labelling tool | Ours (Python) | Picks frontier goals on the live map, decides when delivery may start, hands navigation over | `carehome_navigation/carehome_navigation/` (`exploration.py`, `readiness.py`, `mission.py`, `label_destination.py`) |
| Task manager scheduling core | Ours (Python, no ROS) | `adaptive`, `fixed_order` and legacy `baseline` policies; attempts, retries, deadlines, staff alerts, event log | `task_manager/` |
| Task manager ROS adapter | Ours (Python) | Connects the core to Nav2 and the delivery topics; turns Nav2 error codes into retry reasons | `carehome_task_manager/carehome_task_manager/` (`node.py`, `nav2_bridge.py`) |
| Blockage detector | Ours (Python) | Reports `BLOCKED`, `PROGRESS` or `UNKNOWN` from the progress in Nav2 feedback | `carehome_navigation/carehome_navigation/blockage_detector.py` |
| Doorway look-first behaviour tree | Ours (XML on stock Nav2 nodes) | Before entering a room, the robot looks at its doorway from the corridor so fresh rays clear the stale map. It hard-codes the three fixture room goals and approach points, so it is a scenario-specific workaround; the mission does not use it. On for S3 runs. | `carehome_navigation/config/behavior_trees/doorway_look_first.xml` |
| Worlds, trolley, people walker, request sender | Ours | Care-home worlds (open, blocked, all blocked, with people), S2 people, scenario requests and the S3 trolley removal | `carehome_simulation/worlds/`, `carehome_task_manager/carehome_task_manager/` (`people_walker.py`, `request_sender.py`) |
| Custom robot model | Ours | The delivery robot from the proposal; the stock TurtleBot3 Burger stays selectable | `carehome_simulation/urdf/`, `carehome_simulation/models/carehome_delivery_robot/`, `carehome_simulation/config/robots.json` |
| Paired runner, metrics, figures | Ours (Python) | Runs and checks matched pairs, summarises them, draws figures | `experiments/` |
| Mapping and localisation evaluations | Ours (Python) | Compare SLAM maps and poses with Gazebo ground truth, offline | `experiments/*_evaluation/` |

Package paths are under `ros2_ws/src/`.

## Evidence in this repository

The first four rows were all run on the frozen tag `experiments-final`
(`993d4d3`) with the custom robot's 8 m LiDAR: three final results and the
diagnostic runs. The paired runs and official missions record the commit; for the
localisation trials and the diagnostic runs it was checked when they were run.
The rows after them are development history. The custom robot's LiDAR range was 3.5 m until
5 December 2026 (SLAM uses the same limit per robot): rows dated before then, and
runs 1-2 of the first 5 December missions, used 3.5 m.

| Result | What was run | Robot | n | Where | Status |
| --- | --- | --- | --- | --- | --- |
| **Paired Gazebo experiments, final** | `fixed_order` and `adaptive` for 9 scenarios × 5 seeds; delivery only, fresh SLAM map, fixture room coordinates | Custom | 45 pairs (90 runs) | [experiments/reported/2026-12-06/](experiments/reported/2026-12-06/README.md) | All 90 runs on the tag; none excluded or repeated. With one room permanently blocked, adaptive settled every request (delivered or failed) sooner in 5 of 5 pairs (mean S4: 380 vs 627 s; S7: 384 vs 635 s) and delivered S7's urgent request in 5 of 5 pairs (mean 106 s), against fixed order's 2 of 5 (about 580 s). When the doorway trolley left after 60 s (S3_60), adaptive served the urgent room later on average (mean 159 vs 130 s): in 2 of 5 pairs it went to Room 1 first and was 54 and 108 s later; in the other three it was within 20 s either way. Totals: 108 vs 96 of 135 delivered (110 were reachable). All 14 reachable requests that fixed order lost ended in a Nav2 transform-timing abort (error 102) 470–687 s after the robot was ready, which neither policy retries. No adaptive run recorded this abort, and every adaptive run with a reachable room had finished by 456 s, so these totals do not separate scheduling from run length. Adaptive lost 2 reachable urgent requests that fixed order delivered (S2 and S3_300, seed 5), each after three blockage cancellations. Raw runs outside Git. |
| **End-to-end missions, final, 6 Dec 2026** | Exploration; room labels chosen from the live map by an AI agent operator through the label tool (missions 02-05; mission_01 got no labels while that change awaited approval); S1 requests; RViz, a 30-topic bag and screen recording | Custom | 5 (+1 supplementary) | [experiments/final_missions/2026-12-06-nur/](experiments/final_missions/2026-12-06-nur/README.md) | 4 of 5 reached readiness; 2 of 5 handed over and delivered 3/3 (supplementary mission_06 also did). The three failures were stops by the mission node's own checks, not Nav2 aborts (root causes were not established in these runs): odometry stamped more than 0.5 s ahead of the node's clock (01), the node's clock reported unavailable or not advancing for over 3 s of wall time (03), and the readiness re-check at the grant (04). |
| **Diagnostic missions, 6 Dec 2026** | The same code with RViz and recording off, scripted labels, and a clock-lag probe | Custom | 2 | [experiments/diagnostics/2026-12-06/](experiments/diagnostics/2026-12-06/README.md) | Both handed over and delivered 3/3. The mission node's clock lagged the simulator by up to 1.37 s on a busy computer and 0.74 s on a quiet one (the future-stamp limit is 0.5 s), and one gap between mission ticks was 2.93 s (the clock-pause check fires after 3 s). This fits the stops of missions 01 and 03 but did not reproduce them; mission 04 is not explained. |
| **Mapping, exploration and localisation, final** | SLAM maps of official missions 02-05 at readiness; three Room 2 navigation trials from the start pose | Custom | 4 / 3 | [experiments/final_evaluation/](experiments/final_evaluation/README.md) | Floor mapped 92.70 ± 1.99%, mapping RMSE 4.81 ± 0.71 cm (mapped occupied cells to the nearest true surface), exploration to readiness 335.8 ± 32.0 sim s; localisation RMSE 1.56 ± 0.47 cm, room entry 3/3, final goal error 21.03 ± 0.75 cm (0/3 within 20 cm). |
| End-to-end mission, 30 Nov 2026 | Exploration, handover, one Room 1 delivery | TurtleBot3 Burger | 1 | [simulation/README.md](simulation/README.md#autonomous-mission) | Delivered 0.15 m from the labelled target. Manual labels. Raw data outside Git. |
| End-to-end mission, 1 Dec 2026 | Exploration, handover, one Room 1 delivery | Custom | 1 | [experiments/README.md](experiments/README.md#recorded-end-to-end-missions) | Inside the room, but 0.20209 m from the target, outside the strict 0.20 m check. Raw data outside Git. |
| End-to-end mission, 1–2 Dec 2026 | Exploration, then three deliveries with a trolley placed and removed by hand | Custom | 1 | [experiments/README.md](experiments/README.md#recorded-end-to-end-missions) | All three delivered inside their rooms; two of the three were outside the 0.20 m point check. Room 2 was postponed on a planner error, not on detector evidence. Raw data outside Git. |
| End-to-end missions, 5 Dec 2026 | Exploration with the room labels given through the label tool by a scripted stand-in for the operator, then S1 requests | Custom | 3 | [simulation/README.md](simulation/README.md#exploration-with-the-custom-robot) | None reached handover: one TIMEOUT (Room 2 route never validated) and two PARTIAL (exploration ran out of admissible goals before Room 3's stopping disk was seen clear). Runs 1 and 2 used the committed robot; run 3 tested an uncommitted 8 m lidar. Causes and logs summarised there. Raw data outside Git. |
| End-to-end missions, 5 Dec 2026, after the fix | The same, with the 8 m lidar and corridor first | Custom | 6 | [simulation/README.md](simulation/README.md#exploration-with-the-custom-robot) | All six handed over (239–327 s after launch, wall clock) and delivered 3/3, the last two on the final commit. Development runs: scripted labels, RViz off and no ROS bag, so not comparable with the official runs above. Raw data outside Git. |
| Mapping evaluation | Partial map, robot driven by hand | TurtleBot3 Burger | 1 | [experiments/mapping_evaluation/](experiments/mapping_evaluation/README.md) | Preliminary pipeline check; 26% of the floor mapped; older code. Superseded by the final evaluation. |
| Autonomous mapping evaluation | One exploration mission, recorded 1 Dec 2026 | Custom | 1 | [experiments/autonomous_mapping_evaluation/](experiments/autonomous_mapping_evaluation/README.md) | Recorded before the start-up change in `5cb0e10`, with the 3.5 m LiDAR. Superseded by the final evaluation. Summary results committed; raw recording outside Git. |
| Localisation evaluation | Navigation to Room 2 on a fresh map, no exploration | Custom | 3 | [experiments/localisation_evaluation/](experiments/localisation_evaluation/README.md) | Recorded at `5a87659`, before `5cb0e10`, with the 3.5 m LiDAR. Superseded by the final evaluation. Summary CSVs and figures committed; raw recordings outside Git. |
| Localisation evaluation, historical | Same, earlier code | TurtleBot3 Burger | 3 | [raw_historical/](experiments/localisation_evaluation/raw_historical/README.md) | Raw recordings committed; `historical_drift.py` reproduces the drift table exactly. |

## Repository map

```text
.devcontainer/            Docker image, build script, browser desktop
ros2_ws/src/
  carehome_interfaces/    delivery messages and services
  carehome_simulation/    worlds, robot model, SLAM launch and settings
  carehome_navigation/    Nav2 settings, exploration, mission, blockage detector, C++ plugins
  carehome_task_manager/  ROS adapter, request sender, people walker, scenario files
task_manager/             scheduling core (plain Python, no ROS)
experiments/              paired runner, metrics, figures and the evaluations
simulation/               Gazebo check scripts
tests/                    unit and integration tests
third_party/patches/      SLAM Toolbox patches
docs/                     interface contracts and the development log
```

Detailed documents:

- [simulation/README.md](simulation/README.md): the simulation, the robot,
  mapping, navigation checks, the blockage detector, the full mission and room
  labelling, with dated development notes.
- [experiments/README.md](experiments/README.md): paired experiments, scenarios,
  metrics and the recorded end-to-end missions.
- [docs/interfaces.md](docs/interfaces.md): module and ROS contracts.
- Final results: [paired delivery](experiments/reported/2026-12-06/README.md),
  [missions](experiments/final_missions/2026-12-06-nur/README.md),
  [mapping, exploration and localisation](experiments/final_evaluation/README.md),
  [diagnostics](experiments/diagnostics/2026-12-06/README.md).
- Earlier evaluations (historical): [mapping](experiments/mapping_evaluation/README.md),
  [autonomous mapping](experiments/autonomous_mapping_evaluation/README.md),
  [localisation](experiments/localisation_evaluation/README.md).
- [docs/development-log.md](docs/development-log.md): the earlier README, with
  the team's roles and the development history.

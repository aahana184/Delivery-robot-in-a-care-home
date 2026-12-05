# Development log

This is the earlier top-level README, kept for history (only its link paths were changed for this folder); the current overview is the [README](../README.md).

---

# Adaptive Care-Home Delivery Robot

A University of Birmingham Intelligent Robotics group project exploring
autonomous delivery in a simulated care home.

We aim to build a robot that explores an unfamiliar environment, creates
a map and delivers items to resident rooms. Our main focus is a task
manager that changes delivery order when a destination becomes blocked.

## Aim

Does adapting the delivery strategy improve delivery success rate,
completion time and high-priority delivery delay compared with a
fixed-order controller using Nav2 retries?

## Approach

The mission selects autonomous frontiers from the live SLAM map, then transfers
navigation to delivery after terminal exploration and validated operator room
labels. SLAM Toolbox builds the map and estimates pose from sensor observations.
Abdul's Nav2 and collision monitor are preserved. Fresh-map startup now uses a
pinned SLAM fix for valid no-return laser rays; frontier reachability uses exact
circle-to-cell clearance. SLAM's precise scan-admission gate honours rotation as
well as translation; this corrects dropped sensing turns without lowering the
configured motion thresholds. Frontier goals reserve Nav2's stopping tolerance
as well as 0.22 m. The global costmap clears historical moving obstacles only with fresh
laser rays; old free cells cannot erase newer map occupancy. Real autonomous exploration and
standalone deliveries have run. Frontier selection now checks both live SLAM and
the current Nav2 master, keeps alternative stand-offs and defers unchanged
attempted poses. Independent execution validation still checks returned paths
and endpoints. Exploration route selection and returned-plan admission reserve a
configurable 0.10 m for tracking; the 0.22 m execution guard remains unchanged.
This is a development reserve, not a demonstrated tracking-error bound. A nominally
safe start below it can use a certified transition of at most 0.5 m; both grids,
the full swept path and subsequent planning reserve remain checked. Focused
Gazebo exit/stopped-corridor checks passed. A connector follow-up constructs certified
forward joins and keeps admitted paths stable within checked tracking allowance;
recorded cases and short controlled Gazebo checks pass.
The project uses `READY_FOR_DELIVERY_WITH_RESIDUALS` for observed, manually
labelled destinations with current known-free routes, fresh coherent localisation
and terminal-confirmed ownership release. Useful unexplored space is reported
explicitly; this does not claim COMPLETE or explicit lecturer approval. Candidate retries
now distinguish 5 cm stand-offs within a 0.5 m bin, with a permanent 240-attempt
work cap under the current settings. A short autonomous Gazebo check executed a
new alternative beyond the old bin quota, with 1.423 m offline-confirmed motion.
The single subsequent full mission ended PARTIAL at ROS 662.792 s: 26 Nav2
successes, 214 aborts and work-cap exhaustion. Repeated start-connection admission
failures prevented further exploration. Room 3 remained unobserved; only Rooms 1
and 2 were manually labelled. No readiness, handover or delivery was achieved.
The run retained 170 frontier cells and 35.675 m² unknown within its map extent.
Earlier failed, PARTIAL and TIMEOUT recordings remain unchanged.

On 30 November 2026, one fresh run of the operational policy demonstrated
terminal-confirmed handover and one real Room 1 delivery. Readiness explicitly
retained 302 frontier cells and 36.6175 m² unknown; all room names were manual
associations of observed interior patches. Nav2 success and DELIVERED matched,
and offline physical arrival was 0.15135 m from the target. This is an operational
demonstration with residuals, not COMPLETE. Evidence and commands are in
[the simulation run instructions](../simulation/README.md#autonomous-mission).
Required recording was checked only after shutdown. The 2 m
loop-search window remains a candidate; local tracking bias and historical SLAM
obstacle persistence remain reliability issues. Actual outcomes and handover
limitations are recorded in [simulation/README.md](../simulation/README.md).

The Python task manager chooses deliveries using urgency and path
cost. Its optional adaptive policy safely cancels and postpones a persistently
blocked request, serves another room, then reassesses it after a cooldown.
Priority is preserved, with retry and request-time limits. The standalone
delivery stack uses real Nav2 and live progress-based blockage
observations. Synthetic map/action tests verify policy and ownership boundaries;
real Gazebo results are listed separately in the simulation instructions.

For example, if Room 2 has the most urgent request but cannot be
reached, the robot can deliver to Room 1 first. It then reassesses
Room 2 before deciding whether to continue to Room 3.

Barcode sorting, allergy checks, wristband verification, medication
compartment control and real clinical deployment are outside the scope.

## Tools

- ROS 2 Jazzy
- Gazebo Harmonic
- Nav2
- SLAM Toolbox
- Python

Gazebo Harmonic is our confirmed simulator for ROS 2 Jazzy. Nur owns the
care-home world and simulation setup. The custom delivery robot from the
proposal (0.60 × 0.50 m, 1.10 m tall; a TurtleBot3 Burger remains selectable) runs in a
simple care-home layout with three resident rooms, a nurse station and kitchen.
The minimal room is retained for regression checks.

## Run locally

The scheduler, explicit states, injected clock and navigation/path-cost mocks
use only the Python standard library. From the repository root:

```sh
python3 -m unittest discover -v
python3 -m task_manager.demo
python3 -m task_manager.adaptive_demo
```

The deterministic demo reports mock arrivals at Room 2, Room 1, then Room 3.
The adaptive demo covers persistent/temporary blockage and retry exhaustion;
these mock results do not establish an experimental improvement. The core has
been tested with Python 3.9.6 and 3.12.3.

## ROS 2 Dev Container

With Docker Desktop running and Microsoft's Dev Containers extension installed,
open this repository in VS Code and select **Dev Containers: Reopen in Container**
from the Command Palette (Cmd+Shift+P on Mac). First creation installs the package
dependencies and builds the ROS packages. The whole repository stays mounted;
changes remain in your checkout. Rebuild the container after changing package
manifests or its Dockerfile.

From a terminal inside the container, at the repository root:

```sh
bash .devcontainer/setup.sh
bash .devcontainer/verify.sh
bash .devcontainer/verify_adaptive.sh
```

The setup command rebuilds the packages after source changes. Verification runs
Python tests, colcon tests and a real ROS mock smoke test, then stops its mock
processes. Logs are under the ignored `ros2_ws/log/` directory. Build, launch and
matching navigation-success/`DELIVERED` status were verified on Apple Silicon
using Ubuntu 24.04 arm64, ROS 2 Jazzy and Python 3.12.3. No colcon package tests are
registered yet; the Python suite and ROS smoke test provide the current checks.

See [the interface guide](interfaces.md#configuration-and-shared-jazzy-checks)
for the delivery contract. The existing [simulation instructions](../simulation/README.md#autonomous-mission)
cover the integrated mission, RViz room labelling, deliveries, safe stopping and
standalone navigation checks. Historical simulation results are distinguished
from the new integration's synthetic checks.

## Evaluation

We will compare the adaptive task manager with a fixed-order baseline
under the same navigation settings and delivery scenarios.

We will measure delivery success rate, task completion time and
high-priority delivery delay. Unfinished deliveries and failed
urgent requests are reported alongside completed deliveries.

Experiment definitions are in [experiments/README.md](../experiments/README.md).
Module contracts are in [docs/interfaces.md](interfaces.md).

## Team

| Member | Main responsibility |
| --- | --- |
| Nur | Task manager, decision policy, unit tests and simulation setup |
| Fatima | Exploration, SLAM and mission controller |
| Abdulmajeed | Nav2 integration and safety stop |
| Aahana | Request sender, blockage detection and test scenarios |
| Jinda | Logging, baseline controller and experiments |

Each member works on their named branch: `nur`, `fatima`,
`abdulmajeed`, `aahana` or `jinda`. Create missing branches from committed
`main` and preserve existing ones. Fetch and merge updates from the
remote personal branch and `origin/main` before work and after merging.
Changes need pair-partner review before merging into `main`; keep
personal branches afterwards and preserve shared history.

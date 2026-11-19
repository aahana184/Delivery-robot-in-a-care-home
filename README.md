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

The intended system uses autonomous exploration to choose where to go,
while SLAM Toolbox builds a map and estimates pose from sensor
observations. Sensor-based SLAM now runs with manual driving or bounded test
motion. Autonomous exploration, Nav2 navigation and mission handover remain
integration work.

The Python task manager chooses deliveries using urgency and path
cost. Its optional adaptive policy safely cancels and postpones a persistently
blocked request, serves another room, then reassesses it after a cooldown.
Priority is preserved, with retry and request-time limits. This works with
Python and ROS mocks; real Gazebo/Nav2 integration remains unverified.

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
care-home world, robot and simulation setup. A TurtleBot3 Burger runs in a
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

See [the interface guide](docs/interfaces.md#configuration-and-shared-jazzy-checks)
for manual delivery commands. For Gazebo, sensor checks and mapping with
RViz/teleoperation, see
[simulation setup](simulation/README.md#sensor-based-mapping). Nav2 navigation to a
room is in [Nav2 navigation](simulation/README.md#nav2-navigation-first-target-reach-one-room);
it has not yet been connected to the task manager.

## Evaluation

We will compare the adaptive task manager with a fixed-order baseline
under the same navigation settings and delivery scenarios.

We will measure delivery success rate, task completion time and
high-priority delivery delay. Unfinished deliveries and failed
urgent requests are reported alongside completed deliveries.

Experiment definitions are in [experiments/README.md](experiments/README.md).
Module contracts are in [docs/interfaces.md](docs/interfaces.md).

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

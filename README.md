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
observations. Nav2 handles navigation to the selected destination.

The Python task manager chooses deliveries using urgency and path
cost. The proposed adaptive policy would postpone a persistently blocked request,
serve another room and reconsider the blocked destination later.
Postponed requests keep their original priority, with retry limits
to bound repeated attempts. This adaptive extension is not implemented yet.

For example, if Room 2 has the most urgent request but cannot be
reached, the robot can deliver to Room 1 first. It then reassesses
Room 2 before deciding whether to continue to Room 3.

Barcode sorting, allergy checks, wristband verification, medication
compartment control and real clinical deployment are outside the scope.

## Tools

- ROS 2 Jazzy
- Webots
- Nav2
- SLAM Toolbox
- Python

Webots is our confirmed simulator. Abdulmajeed is already designing the
care-home environment in it. Only the Webots version and robot model
remain unconfirmed.

## Run locally

The scheduler, explicit states, injected clock and navigation/path-cost mocks
use only the Python standard library. From the repository root:

```sh
python3 -m unittest discover -v
python3 -m task_manager.demo
```

Verified with Python 3.9.6. The deterministic demo reports mock arrivals at
Room 2, Room 1, then Room 3. ROS adapter and mock action-server source is available;
its build and runtime remain unverified here because ROS 2 is unavailable. Shared Jazzy build and smoke
test instructions are in [the interface guide](docs/interfaces.md#configuration-and-shared-jazzy-checks).
Webots integration is not implemented.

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
| Nur | Task manager, decision policy and unit tests |
| Fatima | Exploration, SLAM and mission controller |
| Abdulmajeed | Simulation, robot model, development environment and safety stop |
| Aahana | Request sender, blockage detection and test scenarios |
| Jinda | Logging, baseline controller and experiments |

Each member works on their named branch: `nur`, `fatima`,
`abdulmajeed`, `aahana` or `jinda`. Create missing branches from committed
`main` and preserve existing ones. Fetch and merge updates from the
remote personal branch and `origin/main` before work and after merging.
Changes need pair-partner review before merging into `main`; keep
personal branches afterwards and preserve shared history.

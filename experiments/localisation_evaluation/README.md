
# Localisation and Navigation Performance Evaluation

> **Historical.** These results were recorded with the 3.5 m LiDAR, before 5 December 2026.
> The final results on `experiments-final` (custom robot, 8 m LiDAR) are in
> [../final_evaluation/](../final_evaluation/README.md).

## 1. Overview

This evaluation investigates localisation accuracy, navigation path
deviation, obstacle clearance and repeatability within a simulated
care-home environment using ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox
and Nav2.

Two experimental configurations are documented:

- Primary evaluation: three custom care-home delivery robot trials,
  conducted on 1 December 2026.
- Historical evaluation: three TurtleBot3 Burger trials, conducted
  on 27 November 2026.

The configurations are analysed separately because both the robot
and navigation implementation changed between experiments.

## 2. Experimental objectives

- Quantify positional and orientation localisation errors.
- Measure ground-truth and estimated navigation path deviation.
- Evaluate geometric obstacle clearance.
- Assess navigation status, room entry and physical goal attainment.
- Investigate repeatability across independent trials.

## 3. Experimental setup

| Parameter | Primary evaluation |
|---|---|
| Robot | carehome_delivery_robot |
| Body footprint | 0.60 x 0.50 m |
| Environment | care_home |
| Simulator | Gazebo Harmonic |
| Middleware | ROS 2 Jazzy |
| Localisation | SLAM Toolbox |
| Navigation | Nav2 |
| Destination | Room 2 |
| Initial world position | (-3.1, -4.0) m |
| Initial orientation | Approximately 0 degrees |
| Sampling frequency | Approximately 10 Hz |
| Formal trials | 3 |
| GUI and RViz | Disabled |

Each trial began with a fresh simulation and navigation launch.
The environment, configured starting position and destination were
consistent across trials.

The SLAM map was constructed during navigation rather than using
a fully explored pre-existing map.

These experiments evaluate standalone navigation, not the complete
autonomous exploration-to-delivery mission.

## 4. Dependencies

The evaluation requires Python 3, NumPy, Matplotlib, Shapely,
ROS 2 Python libraries, TF2, carehome_navigation and
carehome_simulation.

Additional Python dependencies can be installed inside the
development container using:

```bash
sudo apt-get update
sudo apt-get install -y python3-numpy python3-matplotlib python3-shapely
```

The evaluation uses ground-truth environment geometry from:

`experiments/mapping_evaluation/data/ground_truth_geometry.csv`

This contains the positions and dimensions of 19 environmental
objects, including walls, beds and counters.

Robot footprint configurations are obtained from:

`ros2_ws/src/carehome_simulation/config/robots.json`

## 5. Implementation

| Script | Purpose |
|---|---|
| record_trajectory.py | Records ground-truth poses, estimated poses, timestamps, navigation paths and action status events |
| robot_footprint.py | Loads robot-specific footprint geometry |
| evaluate_trajectory.py | Calculates localisation, path deviation, clearance and navigation outcome metrics |
| plot_trajectory.py | Generates trajectory and navigation performance figures |
| summarise_trials.py | Aggregates trial-level metrics and navigation outcomes |

The recorder saves the declared robot identity in metadata.json.
The evaluator checks that the requested robot matches the recorded
metadata before calculating results.

The robot identity is supplied through the command-line configuration
rather than independently detected from the simulation. If `--robot` is
not given, the recorder and the evaluator use the `CAREHOME_ROBOT`
environment variable (the launch files follow it too), then the default
in `robots.json`. metadata.json also records which of these was used
(`robot_source`).

If the recorder finishes without any estimated pose or without any
plan, it prints a warning that says what is missing instead of
"Recording complete".

The plotting script checks that its required inputs exist before
generating figures. Existing figures are preserved when inputs
are missing.

## 6. Data collection and synchronisation

Ground-truth robot poses are obtained from:

`/simulation/ground_truth`

Estimated poses are obtained from the TF2 transformation:

`map -> base_footprint`

Global navigation paths are obtained from:

`/plan`

Navigation action status changes are obtained from:

`/navigate_to_pose/_action/status`

Ground-truth samples are recorded at approximately 10 Hz.
Estimated poses are retrieved using the corresponding ground-truth
simulation timestamps.

Samples are temporarily buffered to allow the required TF2
transformations to become available.

Unmatched samples are retained in raw recordings but excluded
from localisation and orientation error calculations.

## 7. Coordinate alignment

Gazebo ground-truth poses are expressed in world coordinates,
whereas SLAM poses and Nav2 paths are expressed in map coordinates.

The initial estimated position was approximately (0, 0), while
the Gazebo starting position was approximately (-3.1, -4.0).

The following fixed translation was applied:

- x_world = x_map - 3.1
- y_world = y_map - 4.0

The initial map and world orientations were approximately aligned,
so no rotational correction was applied.

Stationary initial poses were checked during the historical
evaluation and the first custom robot trial.

A fixed initial transformation was used rather than fitting the
complete estimated trajectory to ground truth, which could conceal
localisation drift.

## 8. Evaluation methodology

### 8.1 Positional localisation error

Positional localisation error is the Euclidean distance between
the estimated and ground-truth robot positions after coordinate
alignment.

Mean error describes typical localisation accuracy, while root
mean squared error (RMSE) places greater emphasis on larger errors.

Maximum error identifies the largest observed positional deviation.

### 8.2 Orientation error

Orientation error is the absolute angular difference between the
estimated and ground-truth yaw angles.

Angular differences are wrapped to account for discontinuities
at plus or minus 180 degrees. Results are expressed in degrees.

### 8.3 Path deviation

Path deviation is calculated as the shortest Euclidean distance
between a robot position and the most recently received global
navigation path within the evaluation period.

Two complementary measurements are calculated:

- Ground-truth path deviation: distance between the actual Gazebo
  robot position and the latest navigation path.
- Estimated path deviation: distance between the SLAM-estimated
  position and the same navigation path.

Estimated positions and navigation paths are transformed into
world coordinates using the fixed initial alignment.

Samples without an available navigation path are excluded.
Estimated path deviation additionally requires a matched TF pose.

Both measurements use a continuously updated reference path.
Ground-truth deviation incorporates localisation inaccuracies,
whereas estimated deviation describes proximity to the path
within the robot's estimated coordinate system.

Neither measurement independently isolates controller accuracy,
because Nav2 repeatedly replans using its estimated position.

The initial planned path is included in the trajectory figure
for visual interpretation only.

### 8.4 Robot-specific obstacle clearance

Environmental obstacles are represented using rectangular
ground-truth geometry.

The custom delivery robot footprint is loaded from robots.json
and consists of four corners:

- (0.30, 0.25) m
- (0.30, -0.25) m
- (-0.30, -0.25) m
- (-0.30, 0.25) m

This represents a rectangular footprint measuring 0.60 x 0.50 m.

The footprint is rotated according to the ground-truth yaw and
translated to the ground-truth robot position.

Shapely calculates the shortest distance between the transformed
footprint and each environmental obstacle. The minimum distance
is recorded as obstacle clearance.

The current implementation also supports the configured
TurtleBot3 Burger circular footprint with a radius of 0.11 m.

Historical TurtleBot3 results retain their original rectangular
footprint approximation:

- Minimum x: -0.102 m
- Maximum x: 0.038 m
- Minimum y: -0.089 m
- Maximum y: 0.089 m

Historical clearance results have not been recalculated using
the new footprint implementation.

Clearance is an approximate geometric measurement rather than
direct collision detection.

### 8.5 Navigation evaluation period

The evaluation period begins at the navigation goal timestamp
and ends when the terminal action status is received.

This excludes stationary recording periods before and after
navigation.

The end timestamp may include a small communication delay.

Final goal errors and room entry are calculated using the last
available trajectory sample within the evaluation period.

The physical goal tolerance is 0.20 m.

Navigation success, room entry and physical goal attainment are
reported separately because they measure different outcomes.

### 8.6 Repeatability and aggregation

Performance metrics are calculated independently for each trial.

Continuous performance measurements are summarised across
successful Nav2 trials using the mean and sample standard deviation,
giving each trial equal weight.

Room entry and physical goal attainment rates include known binary
outcomes from successful, aborted and canceled navigation trials.

Unknown outcomes are excluded from the corresponding rate
denominator and remain visible in the trial results.

Explicit successful-outcome counts and valid-trial counts
are included in the combined results.

## 9. Preliminary validation

A preliminary TurtleBot3 navigation trial was used to validate
the recording, evaluation and visualisation pipeline.

It was excluded from the formal combined analysis because its
evaluation period was defined differently.

## 10. Primary results: Custom delivery robot

### 10.1 Individual trial results

| Metric | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Mean localisation error (cm) | 7.12 | 9.73 | 7.81 |
| Localisation RMSE (cm) | 8.88 | 12.63 | 11.00 |
| Maximum localisation error (cm) | 15.80 | 21.66 | 19.54 |
| Mean orientation error (deg) | 0.33 | 0.40 | 0.25 |
| Orientation RMSE (deg) | 0.36 | 0.42 | 0.29 |
| Mean ground-truth path deviation (cm) | 5.38 | 7.03 | 6.16 |
| Ground-truth path deviation RMSE (cm) | 7.72 | 10.68 | 9.37 |
| Maximum ground-truth path deviation (cm) | 18.98 | 24.30 | 23.14 |
| Mean estimated path deviation (cm) | 2.15 | 2.06 | 2.25 |
| Estimated path deviation RMSE (cm) | 2.61 | 2.58 | 2.72 |
| Maximum estimated path deviation (cm) | 6.65 | 7.30 | 7.37 |
| Mean obstacle clearance (cm) | 59.84 | 60.35 | 60.02 |
| Minimum obstacle clearance (cm) | 30.25 | 30.31 | 29.96 |
| Estimated final goal error (cm) | 20.17 | 19.48 | 19.76 |
| Ground-truth final goal error (cm) | 22.99 | 22.58 | 23.84 |
| Simulation duration (s) | 60.66 | 61.67 | 58.75 |
| Evaluated pose samples | 594 | 605 | 576 |
| Evaluated pose matching (%) | 100 | 100 | 100 |
| Zero-clearance samples | 0 | 0 | 0 |
| Nav2 reported success | Yes | Yes | Yes |
| Ground-truth room entry | Yes | Yes | Yes |
| Within physical goal tolerance | No | No | No |

These three trials were recorded on 1 December 2026 at commit 5a87659,
before the SLAM start-up change in 5cb0e10.

### 10.2 Combined results

| Metric | Mean | Sample SD |
|---|---:|---:|
| Mean localisation error (cm) | 8.22 | 1.36 |
| Localisation RMSE (cm) | 10.84 | 1.88 |
| Maximum localisation error (cm) | 19.00 | 2.97 |
| Mean orientation error (deg) | 0.33 | 0.07 |
| Orientation RMSE (deg) | 0.36 | 0.07 |
| Mean ground-truth path deviation (cm) | 6.19 | 0.83 |
| Ground-truth path deviation RMSE (cm) | 9.26 | 1.48 |
| Maximum ground-truth path deviation (cm) | 22.14 | 2.80 |
| Mean estimated path deviation (cm) | 2.15 | 0.10 |
| Estimated path deviation RMSE (cm) | 2.64 | 0.07 |
| Maximum estimated path deviation (cm) | 7.11 | 0.40 |
| Mean obstacle clearance (cm) | 60.07 | 0.26 |
| Minimum obstacle clearance (cm) | 30.18 | 0.19 |
| Estimated final goal error (cm) | 19.80 | 0.35 |
| Ground-truth final goal error (cm) | 23.14 | 0.64 |
| Simulation duration (s) | 60.36 | 1.48 |
| Pose matching (%) | 100.00 | 0.00 |
| Zero-clearance samples | 0.00 | 0.00 |

| Navigation outcome | Successful outcomes | Rate |
|---|---:|---:|
| Nav2 reported success | 3/3 | 100% |
| Ground-truth room entry | 3/3 | 100% |
| Physical goal attainment within 20 cm | 0/3 | 0% |

The lowest observed obstacle clearance was 29.96 cm.

[Combined custom robot results](results/delivery_combined/combined_trial_metrics.csv)

### 10.3 Data quality

| Recording metric | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Total ground-truth samples | 2000 | 1485 | 1357 |
| Matched pose samples | 2000 | 1484 | 1357 |
| Unmatched pose samples | 0 | 1 | 0 |
| Recorded global paths | 60 | 63 | 59 |
| Evaluated pose samples | 594 | 605 | 576 |
| Evaluated pose matching (%) | 100 | 100 | 100 |

All 1775 samples within the formal evaluation periods were
successfully matched to estimated poses.

Trial 3 contained one evaluation sample without an available
navigation path, leaving 1774 samples for both path deviation
measurements across the three trials.

Full-recording counts and recorded path totals were obtained from
local recordings and recorder terminal outputs. These raw
recordings are retained locally rather than committed to GitHub.

Evaluation-window measurements are supported by the committed
per-trial summary CSVs.

## 11. Primary evaluation visualisations

Each trial contains two figures:

1. Trajectory comparison showing actual and estimated trajectories,
   the initial planned path and environmental obstacles.
2. Navigation performance showing ground-truth and estimated path
   deviation alongside obstacle clearance over time.

### Trial 1

- [Trajectory comparison](results/delivery_room_2_trial_1/trajectory_comparison.png)
- [Navigation performance](results/delivery_room_2_trial_1/navigation_performance.png)

### Trial 2

- [Trajectory comparison](results/delivery_room_2_trial_2/trajectory_comparison.png)
- [Navigation performance](results/delivery_room_2_trial_2/navigation_performance.png)

### Trial 3

- [Trajectory comparison](results/delivery_room_2_trial_3/trajectory_comparison.png)
- [Navigation performance](results/delivery_room_2_trial_3/navigation_performance.png)

## 12. Critical analysis

### Localisation accuracy

Mean positional localisation error was 8.22 cm, with a
between-trial standard deviation of 1.36 cm.

Mean localisation RMSE was 10.84 cm, while the largest observed
positional error across the three trials was 21.66 cm.

The trajectory figures show increasing disagreement between actual
and estimated positions during the later stages of navigation.

This suggests that localisation accuracy was not constant
throughout navigation. Limited distinctive corridor features
may contribute to localisation drift, although this explanation
was not independently tested.

Orientation errors remained comparatively small, with a mean
orientation error of 0.33 degrees.

### Path deviation performance

Mean ground-truth path deviation was 6.19 cm, compared with
an estimated path deviation of 2.15 cm.

Ground-truth deviation was approximately 2.9 times greater
than estimated deviation.

This difference is consistent with localisation inaccuracies
contributing to physical navigation deviation.

The trajectory figures also suggest that the initial planned
paths crossed environmental walls, whereas the executed
trajectories adapted to available passageways.

Planning through incompletely mapped areas may explain this
behaviour, but the cause was not independently isolated.

Continuous replanning prevents either path deviation metric
from independently measuring controller accuracy.

### Obstacle clearance

Mean obstacle clearance was 60.07 cm, with a between-trial
standard deviation of 0.26 cm.

Minimum clearance was also consistent across trials, ranging
from 29.96 cm to 30.31 cm.

These measurements suggest repeatable geometric obstacle
proximity under the tested conditions.

No zero-clearance samples were observed. However, this does
not independently establish collision-free operation.

### Navigation reliability and repeatability

Nav2 reported success in all three trials, and ground-truth
positions confirmed successful room entry.

However, mean estimated final goal error was 19.80 cm,
whereas mean ground-truth final goal error was 23.14 cm.

All three trials exceeded the physical positional tolerance
of 20 cm.

Consequently, successful room entry was achieved in every trial,
but precise physical goal attainment was not achieved.

The final estimated error for Trial 1 was 20.17 cm despite
Nav2 reporting success. The evaluation uses the last available
recorded sample before the terminal event rather than Nav2's
internal goal-checking sample. These measurements are therefore
not necessarily identical.

Simulation duration averaged 60.36 seconds, with a
between-trial standard deviation of 1.48 seconds.

The results indicate consistent performance for the tested
destination but cannot establish general navigation reliability.

## 13. Historical evaluation: TurtleBot3 Burger

The earlier TurtleBot3 evaluation was conducted on 27 November
2026, before PR #9 was merged.

The source revision underlying those experiments was 29daf1d,
based on the simulation and navigation implementation in c968a1f.

The historical results are retained separately and use the
original TurtleBot3 rectangular footprint approximation.

### Historical combined results

| Metric | Mean | Sample SD |
|---|---:|---:|
| Mean localisation error (cm) | 5.91 | 1.20 |
| Localisation RMSE (cm) | 8.86 | 1.49 |
| Maximum localisation error (cm) | 17.31 | 2.54 |
| Mean orientation error (deg) | 0.56 | 0.24 |
| Orientation RMSE (deg) | 0.95 | 0.25 |
| Mean ground-truth path deviation (cm) | 4.74 | 0.64 |
| Ground-truth path deviation RMSE (cm) | 7.00 | 0.75 |
| Maximum ground-truth path deviation (cm) | 19.68 | 2.06 |
| Mean estimated path deviation (cm) | 2.33 | 0.09 |
| Estimated path deviation RMSE (cm) | 2.94 | 0.12 |
| Maximum estimated path deviation (cm) | 9.31 | 0.48 |
| Mean obstacle clearance (cm) | 66.94 | 2.89 |
| Minimum obstacle clearance (cm) | 17.20 | 9.72 |
| Estimated final goal error (cm) | 19.68 | 0.27 |
| Ground-truth final goal error (cm) | 23.61 | 2.51 |
| Simulation duration (s) | 78.31 | 1.38 |

- Nav2 reported success: 3/3.
- Ground-truth room entry: 3/3.
- Physical goal attainment: 0/3.
- Lowest observed clearance: 9.62 cm.

[Historical combined results](results/combined/combined_trial_metrics.csv)

### Historical data quality and drift observations

All 2303 samples within the historical formal evaluation periods
were matched to estimated poses.

The historical raw recordings showed increasing localisation
errors during later navigation stages.

| Localisation measurement | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Mean error during first 40 s (cm) | 1.37 | 0.71 | 0.85 |
| First error reaching 10 cm (s) | 52.64 | 56.99 | 55.37 |
| Final localisation error (cm) | 18.23 | 13.02 | 17.92 |

Historical geometric intersection checks identified intersections
between the initial planned paths and resident_corridor_wall_1
and service_corridor_wall_1.

These drift measurements and wall intersection checks were derived
from the raw recordings, which are now committed in
[raw_historical/](raw_historical/README.md).
`python3 experiments/localisation_evaluation/historical_drift.py`
recomputes the drift table above and the 2303 matched samples exactly
(checked by `tests/test_historical_drift.py`).

### Historical supporting files

- [Trial 1 summary](results/room_2_trial_1/summary_metrics.csv)
- [Trial 1 trajectory](results/room_2_trial_1/trajectory_comparison.png)
- [Trial 1 performance](results/room_2_trial_1/navigation_performance.png)
- [Trial 2 summary](results/room_2_trial_2/summary_metrics.csv)
- [Trial 2 trajectory](results/room_2_trial_2/trajectory_comparison.png)
- [Trial 2 performance](results/room_2_trial_2/navigation_performance.png)
- [Trial 3 summary](results/room_2_trial_3/summary_metrics.csv)
- [Trial 3 trajectory](results/room_2_trial_3/trajectory_comparison.png)
- [Trial 3 performance](results/room_2_trial_3/navigation_performance.png)

### Interpretation of the two configurations

The historical and custom robot results are not a controlled
comparison of robot designs.

Changes to robot geometry, SLAM and Nav2 configurations prevent
observed differences from being attributed to a single factor.

The historical results therefore provide context rather than
an experimental baseline for isolating the effect of robot size.

## 14. Limitations

- Only three trials per configuration and one destination were
  evaluated.
- Experiments were conducted in simulation.
- Initial alignment assumes approximately aligned map and world
  orientations.
- Ground-truth geometry uses simplified rectangular objects.
- Robot footprints approximate horizontal collision geometry.
- Clearance is sampled at approximately 10 Hz, so brief contacts
  between samples may not be detected.
- Dynamic obstacles were not evaluated.
- Clearance calculations apply only to the standard care_home
  environment, not the blocked-door scenario.
- The recorder is intended for standalone navigation rather
  than complete mission launches.
- Continuous replanning may conceal departures from earlier plans.
- Neither path deviation metric independently isolates controller
  performance.
- The latest received path may differ from the path followed
  internally by the controller.
- Navigation goals were predefined test fixtures.
- Stationary recording periods varied between trials.
- Final pose measurements may differ slightly from the internal
  Nav2 goal-checking measurements.
- Robot identity is declared through command-line configuration.
- No controlled alternative localisation or navigation baseline
  was evaluated.
- The raw recordings of the primary custom-robot trials are
  retained locally, so their sample-level findings cannot be
  reproduced from GitHub alone. The historical TurtleBot3 raw
  trials are now committed in
  [raw_historical/](raw_historical/README.md).
- The small number of trials limits statistical generalisation.

## 15. Reproduction instructions

Run the following commands from the repository root inside the
ROS 2 development container.

Ensure the ROS workspace has been built.

### Terminal 1: Launch navigation

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74

ros2 launch carehome_navigation navigation.launch.py \
    world:=care_home \
    robot:=carehome_delivery_robot \
    gui:=false \
    rviz:=false
```

Wait until Nav2 is active.

### Terminal 2: Record trajectory data

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74

python3 experiments/localisation_evaluation/record_trajectory.py \
    --trial delivery_room_2_repeat_1 \
    --robot carehome_delivery_robot
```

Use a unique trial name to avoid overwriting existing recordings.

### Terminal 3: Send navigation goal

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74

ros2 run carehome_navigation navigate_to_room --room room_2
```

Wait for navigation to finish and retain the terminal outcome.

Stop the trajectory recorder using Ctrl+C.

### Retrieve navigation timestamps

```bash
cat experiments/localisation_evaluation/data/delivery_room_2_repeat_1/navigation_events.jsonl
```

Identify the goal timestamp and terminal status receipt timestamp
for the same goal ID. A typed time may be up to 0.5 s away from the
recorded one; the evaluator then uses the recorded time and prints it.
If no recorded event is that close, it stops with an error that lists
the nearest recorded times.

Status 2 indicates execution, status 4 indicates success,
status 5 indicates cancellation and status 6 indicates abortion.

### Evaluate the recorded trial

Replace START and END with the recorded numerical timestamps.

```bash
python3 experiments/localisation_evaluation/evaluate_trajectory.py \
    --trial delivery_room_2_repeat_1 \
    --robot carehome_delivery_robot \
    --room room_2 \
    --start-time START \
    --end-time END
```

### Generate visualisations

```bash
python3 experiments/localisation_evaluation/plot_trajectory.py \
    --trial delivery_room_2_repeat_1
```

Stop the simulation and relaunch before each additional
independent trial.

### Reproduce the existing combined analysis

```bash
python3 experiments/localisation_evaluation/summarise_trials.py
```

The aggregation script currently uses the three custom delivery
robot trials and writes to results/delivery_combined/.

Update the trial names and output directory when analysing
a different set of recordings.

## 16. Output files

Raw recordings are stored locally under data/<trial>/:

- metadata.json
- trajectory.csv
- planned_paths.jsonl
- navigation_events.jsonl

Evaluation outputs are stored under results/<trial>/:

- trajectory_metrics.csv
- summary_metrics.csv
- trajectory_comparison.png
- navigation_performance.png

### Custom robot summary files

- [Trial 1 summary](results/delivery_room_2_trial_1/summary_metrics.csv)
- [Trial 2 summary](results/delivery_room_2_trial_2/summary_metrics.csv)
- [Trial 3 summary](results/delivery_room_2_trial_3/summary_metrics.csv)
- [Combined results](results/delivery_combined/combined_trial_metrics.csv)

Large raw recordings of the custom robot trials and sample-level
evaluation CSVs are retained locally rather than included in the
current Git tree. The historical TurtleBot3 raw trials are the
exception: they are in [raw_historical/](raw_historical/README.md).

Compact summary CSVs and formal trial figures are retained
to support inspection of the reported findings.

Recovery counts and wall-clock durations are not available
from the recorded action events and are excluded from the
automatically generated results.

## 17. Software validation

The first version had seven numerical unit tests. The suite
in `test_evaluate_trajectory.py` now has 44 tests, which also
cover event-time matching, recorder warnings, robot choice,
robot footprints and the trial summary. All 44 pass with NumPy
and Shapely installed (checked on 5 December 2026). The first
seven cover:

- Coordinate alignment.
- Positional localisation error.
- Orientation angle wrapping.
- Obstacle clearance.
- Ground-truth and estimated path deviation.
- Selection of updated navigation paths.
- Handling of missing navigation plans.

Run the tests using:

```bash
python3 -m unittest tests.test_localisation_evaluation -v
```

### Additional review corrections and validation

- The test wrapper skips localisation tests when NumPy or
  Shapely is unavailable.
- Missing-dependency handling was tested successfully.
- Robot-specific footprint dimensions were checked.
- Synthetic obstacle clearance measurements confirmed the
  expected distances for both configured robot footprints.
- Recording metadata checks were introduced to prevent
  evaluation with an undeclared or inconsistent robot identity.
- Three new custom robot trials were recorded and evaluated.
- Combined statistics were generated from all three trials.
- A synthetic successful and aborted trial pair correctly
  produced 50% room entry and physical goal attainment rates.
- A synthetic missing-input test confirmed that existing
  figures were preserved.
- The plotting script passed Python syntax validation.

Earlier synthetic checks also covered single-trial and four-trial
aggregation, missing results and navigation action status handling.

The additional synthetic checks were executed manually.
They are not all included in the automated unit test suite.

A fresh container build and full repository-wide verification
have not been performed.

These checks validate individual evaluation functions and
selected failure cases rather than establishing the reliability
of the entire navigation system.

## 18. Experimental configuration and version limitations

The custom delivery robot experiments were conducted on
1 December 2026, following integration of the custom robot
implementation from PR #11.

The navigation implementation was based on main revision
92a52d2, integrated into the localisation evaluation branch.

The robot-specific evaluation implementation was committed
as 570d5e9 before the custom robot experiments.

The historical TurtleBot3 experiments predate PR #9 and
subsequent navigation and robot configuration changes.

Neither experimental dataset establishes performance for
changes introduced after its respective recording session.

## 19. Future work

Future evaluation should include:

- Additional destinations and starting positions.
- More repeated trials.
- Static and dynamic obstacle scenarios.
- Blocked-door navigation experiments.
- Independent collision and contact measurements.
- Controlled comparisons of localisation and navigation methods.
- Evaluation during autonomous exploration and complete missions.
- Physical robot validation.

The evaluation pipeline can be adapted for these conditions,
provided the obstacle geometry, robot footprint, alignment
and goal configuration are updated appropriately.

## 20. Conclusion

The primary evaluation quantified localisation accuracy,
path deviation, obstacle clearance and navigation repeatability
for the custom care-home delivery robot.

Mean localisation error was 8.22 cm, with a mean localisation
RMSE of 10.84 cm.

Ground-truth path deviation averaged 6.19 cm, compared with
an estimated deviation of 2.15 cm.

All three trials achieved successful room entry, but none
achieved the physical goal tolerance of 20 cm.

Minimum obstacle clearance remained approximately 30 cm
across trials, although collision-free operation was not
independently established.

These findings demonstrate the importance of independent
ground-truth evaluation rather than relying exclusively on
estimated poses or navigation success messages.


# Localisation and Navigation Performance Evaluation

## 1. Overview

This experiment evaluates the localisation accuracy, path-tracking
performance, obstacle clearance and repeatability of the autonomous
care-home delivery robot.

The evaluation uses ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox and
Nav2. Gazebo provides ground-truth robot poses, which are compared
against estimated poses and planned navigation paths.

## 2. Experimental objectives

The objectives are to:

- Quantify positional and orientation localisation errors.
- Evaluate deviation from planned navigation paths.
- Measure the robot's clearance from environmental obstacles.
- Assess navigation success and recovery behaviour.
- Evaluate repeatability across three independent trials.

## 3. Experimental setup

| Parameter | Configuration |
|---|---|
| Robot | TurtleBot3 Burger |
| Environment | care_home |
| Simulator | Gazebo Harmonic |
| Middleware | ROS 2 Jazzy |
| Localisation | SLAM Toolbox |
| Navigation | Nav2 |
| Destination | Room 2 |
| Initial world position | (-3.1, -4.0) m |
| Initial orientation | 0 degrees |
| Approximate sampling frequency | 10 Hz |
| Preliminary trials | 1 |
| Formal trials | 3 |
| RViz | Disabled during data collection |

Each formal trial began with a fresh simulation and navigation
launch using the same configured starting position, environment
and destination.

The SLAM map was constructed during navigation rather than
using a fully explored pre-existing map.

## 4. Dependencies

The evaluation requires:

- Python 3
- NumPy
- Matplotlib
- Shapely
- ROS 2 Python libraries
- TF2
- carehome_navigation
- carehome_simulation

Additional Python dependencies can be installed inside the
development container using:

```bash
sudo apt-get update
sudo apt-get install -y python3-numpy python3-matplotlib python3-shapely
```

The evaluation also uses the ground-truth environment geometry
generated during the mapping evaluation:

experiments/mapping_evaluation/data/ground_truth_geometry.csv

This file contains the positions and dimensions of 19 environmental
objects, including walls, beds and counters.

## 5. Implementation

### record_trajectory.py

Records:

- Gazebo ground-truth robot position and orientation.
- Estimated robot position and orientation from TF2.
- Simulation timestamps.
- Pose matching status.
- Published global navigation paths.
- Navigation action status changes.

### evaluate_trajectory.py

Calculates:

- Positional localisation error.
- Orientation error.
- Path-tracking error.
- Obstacle clearance.
- Mean, RMSE, standard deviation and extreme values.
- Pose matching percentage.
- Number of zero-clearance samples.

### plot_trajectory.py

Generates two figures per trial:

1. Trajectory comparison showing ground truth, estimated trajectory,
   initial planned path and environmental obstacles.
2. Navigation performance showing path-tracking error and obstacle
   clearance over time.

### summarise_trials.py

Aggregates the three formal trials and calculates the mean and
sample standard deviation between trials.

## 6. Data collection and synchronisation

Ground-truth poses were obtained from:

/simulation/ground_truth

Estimated poses were obtained from the TF2 transformation:

map -> base_footprint

Global navigation paths were obtained from:

/plan

Navigation action status was obtained from:

/navigate_to_pose/_action/status

Ground-truth samples were recorded at approximately 10 Hz.

Estimated poses were retrieved using the corresponding ground-truth
simulation timestamps. Samples were temporarily buffered to allow
the required TF2 transformations to become available.

Unmatched samples were retained in the raw recordings but excluded
from localisation and orientation error calculations.

## 7. Coordinate alignment

Gazebo ground-truth poses are expressed in world coordinates,
whereas SLAM poses and Nav2 paths are expressed in map coordinates.

The initial estimated map position was approximately (0, 0), while
the Gazebo starting position was approximately (-3.1, -4.0).

The following fixed translation was therefore applied:

x_world = x_map - 3.1

y_world = y_map - 4.0

The initial map and world orientations were approximately aligned,
so no rotational correction was applied.

The alignment was checked using stationary initial poses.

A fixed initial transformation was used rather than fitting the
estimated trajectory to ground truth, because fitting the entire
trajectory could conceal localisation drift.

## 8. Evaluation methodology

### 8.1 Positional localisation error

Positional localisation error is calculated as the Euclidean
distance between the estimated and ground-truth robot positions
after coordinate alignment.

error = sqrt((x_actual - x_estimated)^2
           + (y_actual - y_estimated)^2)

Mean error describes typical localisation accuracy, while RMSE
places greater emphasis on larger errors.

Maximum error identifies the largest observed positional deviation.

### 8.2 Orientation error

Orientation error is calculated as the absolute angular difference
between the estimated and ground-truth yaw angles.

Angular differences are wrapped to account for discontinuities
at plus or minus 180 degrees.

Results are expressed in degrees.

### 8.3 Path deviation

Path deviation is calculated as the shortest Euclidean
distance between the ground-truth robot position and a
recorded global navigation path.

Each planned path is represented geometrically as a sequence
of connected line segments.

Two complementary measurements are calculated:

#### Latest path deviation

The ground-truth robot position is compared against the
most recently received global navigation path at each
sample timestamp.

Because Nav2 repeatedly updates its global path, this
measurement uses a dynamically changing reference path.

#### Original path deviation

The ground-truth robot position is compared against the
first valid global navigation path received within the
evaluation time window.

This reference path remains fixed throughout the trial,
allowing deviations from the initial planned route to
be quantified independently of subsequent path updates.

#### Interpretation and limitations

Samples without an available reference path are excluded
from the corresponding path deviation calculations.
Unavailable measurements are reported as N/A in the
combined results.

Latest path deviation may underestimate the extent to
which the robot departs from its initial route because
the reference path is continuously updated.

Original path deviation captures departures from the
initial route but does not distinguish necessary route
adaptation from undesirable navigation errors.

Both measurements may be influenced by localisation
error because Nav2 generates paths using the estimated
robot position. Neither measurement independently
isolates the controller's internal tracking accuracy.

### 8.4 Obstacle clearance

Environmental obstacles are represented using rectangular
ground-truth geometry from the mapping evaluation.

The robot is approximated using a conservative rectangular
footprint derived from the TurtleBot3 Burger collision geometry.

Footprint bounds relative to the robot origin:

- Minimum x: -0.102 m
- Maximum x: 0.038 m
- Minimum y: -0.089 m
- Maximum y: 0.089 m

The footprint is rotated according to the ground-truth robot
orientation and translated to its ground-truth position.

Shapely is used to calculate the shortest distance between the
robot footprint and each environmental obstacle.

The minimum distance is recorded as obstacle clearance.

This provides an approximate geometric measure of obstacle
proximity rather than direct collision detection.

### 8.5 Navigation evaluation period

For formal trials, the evaluation period begins at the navigation
goal timestamp and ends when the successful terminal action status
is received.

This excludes stationary recording periods before and after
navigation.

The end timestamp is based on receipt of the action status and
may include a small communication delay.

The preliminary trial used the first received navigation plan
and the final detected robot movement to define its evaluation
period. It was therefore excluded from the formal combined
statistical analysis.

### 8.6 Repeatability

Three formal trials were conducted using the same configured
environment, starting position and destination.

Performance metrics were calculated independently for each trial.

The mean and sample standard deviation of the trial-level
metrics were then calculated, giving each trial equal weight.

The reported standard deviations describe between-trial
variability rather than variability between individual samples.

## 9. Preliminary experiment

The preliminary experiment was conducted to validate the data
recording, evaluation and visualisation pipeline.

| Metric | Result |
|---|---:|
| Mean localisation error | 4.89 cm |
| Localisation RMSE | 6.51 cm |
| Maximum localisation error | 13.25 cm |
| Mean orientation error | 0.59 degrees |
| Orientation RMSE | 1.10 degrees |
| Mean path-tracking error | 3.58 cm |
| Path-tracking RMSE | 4.93 cm |
| Minimum obstacle clearance | 10.45 cm |
| Mean obstacle clearance | 63.50 cm |
| Evaluated samples | 724 |
| Pose matching | 100% |
| Navigation outcome | Success |

The preliminary experiment demonstrated that ground-truth
poses, estimated poses and navigation paths could be recorded
and evaluated successfully.

## 10. Formal experimental results

### 10.1 Individual trial results

| Metric | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Mean localisation error (cm) | 7.00 | 4.62 | 6.12 |
| Localisation RMSE (cm) | 9.99 | 7.18 | 9.41 |
| Maximum localisation error (cm) | 19.30 | 14.45 | 18.20 |
| Mean orientation error (deg) | 0.83 | 0.36 | 0.50 |
| Orientation RMSE (deg) | 1.23 | 0.76 | 0.84 |
| Mean latest path deviation (cm) | 5.10 | 4.00 | 5.11 |
| Latest path deviation RMSE (cm) | 7.33 | 6.14 | 7.53 |
| Maximum latest path deviation (cm) | 20.79 | 17.30 | 20.95 |
| Mean original path deviation (cm) | 67.45 | 64.01 | 63.18 |
| Original path deviation RMSE (cm) | 89.91 | 82.88 | 81.42 |
| Maximum original path deviation (cm) | 192.56 | 172.48 | 167.57 |
| Mean obstacle clearance (cm) | 70.25 | 65.60 | 64.97 |
| Minimum obstacle clearance (cm) | 28.16 | 9.62 | 13.83 |
| Zero-clearance samples | 0 | 0 | 0 |
| Simulation duration (s) | 78.32 | 76.92 | 79.68 |
| Wall-clock duration (s) | 98.1 | 79.6 | 80.8 |
| Recovery attempts | 0 | 2 | 3 |
| Estimated final goal error (cm) | 19.3 | 19.8 | 19.3 |
| Ground-truth final goal error (cm) | 26.36 | 21.46 | 22.99 |
| Evaluated pose samples | 768 | 754 | 781 |
| Pose matching (%) | 100 | 100 | 100 |
| Navigation success | Yes | Yes | Yes |

### 10.2 Combined results

Values are reported as mean plus or minus sample standard
deviation across three formal trials.

| Metric | Mean | SD |
|---|---:|---:|
| Mean localisation error (cm) | 5.91 | 1.20 |
| Localisation RMSE (cm) | 8.86 | 1.49 |
| Maximum localisation error (cm) | 17.31 | 2.54 |
| Mean orientation error (deg) | 0.56 | 0.24 |
| Orientation RMSE (deg) | 0.95 | 0.25 |
| Mean latest path deviation (cm) | 4.74 | 0.64 |
| Latest path deviation RMSE (cm) | 7.00 | 0.75 |
| Maximum latest path deviation (cm) | 19.68 | 2.06 |
| Mean original path deviation (cm) | 64.88 | 2.27 |
| Original path deviation RMSE (cm) | 84.74 | 4.54 |
| Maximum original path deviation (cm) | 177.54 | 13.24 |
| Mean obstacle clearance (cm) | 66.94 | 2.89 |
| Minimum obstacle clearance (cm) | 17.20 | 9.72 |
| Simulation duration (s) | 78.31 | 1.38 |
| Pose matching (%) | 100.00 | 0.00 |
| Zero-clearance samples | 0.00 | 0.00 |

Observed navigation success rate: 3/3 (100%).

The lowest obstacle clearance observed across all three trials
was 9.62 cm.

### 10.3 Data quality

| Recording metric | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Total ground-truth samples | 3042 | 5013 | 2700 |
| Matched pose samples | 3042 | 4984 | 2678 |
| Unmatched pose samples | 0 | 29 | 22 |
| Overall pose matching (%) | 100 | 99.42 | 99.19 |
| Recorded global paths | 96 | 77 | 78 |
| Evaluated pose samples | 768 | 754 | 781 |
| Evaluated pose matching (%) | 100 | 100 | 100 |

All 2303 ground-truth samples within the formal navigation
evaluation periods were successfully matched to estimated poses.

The unmatched samples occurred outside the formal evaluation
periods.

Trial 1 contained one evaluation sample before the first
available navigation plan. Consequently, 2302 samples were
available for path-tracking evaluation across the three trials.

## 11. Visualisations

### Preliminary trajectory comparison

![Preliminary trajectory](results/preliminary_room_2/trajectory_comparison.png)

The figure compares the actual robot trajectory against the
estimated trajectory and initial planned global path.

The initial plan is included for visual reference only.
The trajectory comparison displays the initial planned
path alongside the actual and estimated robot trajectories.
The original path remains fixed, while the latest path
deviation calculations account for subsequent path updates.

### Preliminary navigation performance

![Preliminary performance](results/preliminary_room_2/navigation_performance.png)

The navigation performance figure contains two panels:

- Panel A compares original and latest path deviations
  over elapsed simulation time.

- Panel B displays the minimum distance between the
  robot footprint and the nearest modelled obstacle.

Together, these measurements illustrate route adaptation
and obstacle clearance throughout navigation.

### Formal trial visualisations

Each formal trial contains the same two visualisations.

- [Trial 1 trajectory](results/room_2_trial_1/trajectory_comparison.png)
- [Trial 1 performance](results/room_2_trial_1/navigation_performance.png)
- [Trial 2 trajectory](results/room_2_trial_2/trajectory_comparison.png)
- [Trial 2 performance](results/room_2_trial_2/navigation_performance.png)
- [Trial 3 trajectory](results/room_2_trial_3/trajectory_comparison.png)
- [Trial 3 performance](results/room_2_trial_3/navigation_performance.png)

## 12. Critical analysis

### Localisation accuracy

The mean positional localisation error across the three formal
trials was 5.91 cm, with a sample standard deviation of 1.20 cm.

The mean localisation RMSE was 8.86 cm, indicating that larger
positional deviations occurred during some navigation periods.

Orientation errors were comparatively small, with a mean
orientation error of 0.56 degrees.

These findings demonstrate relatively consistent localisation
performance under the tested conditions.

### Path deviation performance

Across the three formal navigation trials, mean latest
path deviation was 4.74 cm, with a sample standard
deviation of 0.64 cm.

In comparison, mean original path deviation was
64.88 cm, with a sample standard deviation of 2.27 cm.

The substantial difference between these measurements
indicates that the robot departed from its initial
planned route while remaining relatively close to its
continuously updated navigation paths.

Visual inspection of Trial 1 revealed that the initial
planned path intersected an internal wall, whereas the
actual robot trajectory navigated around it.

This may reflect necessary replanning as additional
environmental information became available through SLAM.
However, the precise cause of replanning was not verified.

Latest path deviation may partly reflect localisation
drift because navigation paths are generated using the
estimated robot position. Therefore, neither measurement
should be interpreted as an independent measure of
controller accuracy.

### Obstacle clearance

Mean obstacle clearance was relatively consistent across trials,
at 66.94 cm with a standard deviation of 2.89 cm.

However, minimum obstacle clearance varied considerably,
ranging from 9.62 cm to 28.16 cm.

This indicates that successful navigation does not necessarily
produce identical obstacle proximity across repeated trials.

No zero-clearance samples were observed. However, this does not
independently establish that no physical collisions occurred.

### Navigation reliability and repeatability

All three formal trials successfully reached Room 2.

Simulation duration remained consistent at 78.31 seconds,
with a standard deviation of 1.38 seconds.

Recovery attempts varied between zero and three, demonstrating
differences in navigation behaviour despite successful task
completion.

Wall-clock durations showed greater variability than simulation
durations. Differences in simulation execution speed and
computational load may contribute to this variability, although
these factors were not directly measured.

The observed success rate is encouraging but cannot establish
general navigation reliability from three trials alone.

## 13. Limitations

- Only three formal trials and one destination were evaluated.
- Experiments were conducted in simulation rather than a
  physical care-home environment.
- The initial coordinate transformation assumes aligned map
  and world orientations.
- Ground-truth geometry uses simplified rectangular objects.
- The robot footprint is a conservative rectangular approximation.
- Clearance is sampled at approximately 10 Hz, so brief contacts
  between samples may not be detected.
- Dynamic obstacles were not included in this evaluation.
- Latest path deviation is measured against a continuously
  updated reference path and may conceal substantial
  departures from the original planned route.

- Original path deviation does not distinguish necessary
  replanning and obstacle avoidance from undesirable
  navigation errors.

- Both path deviation measurements are influenced by
  localisation accuracy and cannot independently isolate
  controller performance.

- The initial planned path may intersect obstacles that
  have not yet been identified in the SLAM map. The precise
  causes of subsequent replanning were not independently
  investigated.
- The latest received global path may differ from the path
  currently being followed internally by the controller.
- Navigation goals were predefined test fixtures.
- The stationary period before navigation varied between trials.
- No alternative localisation or navigation baseline was tested.
- The small number of trials limits statistical generalisation.

## 14. Reproduction instructions

Run the following commands from the repository root inside
the ROS 2 development container.

Ensure the ROS workspace has been built and sourced.

### Terminal 1: Launch navigation

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74

ros2 launch carehome_navigation navigation.launch.py \
    world:=care_home rviz:=false
```

Wait until Nav2 is active.

### Terminal 2: Record trajectory data

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74

python3 experiments/localisation_evaluation/record_trajectory.py \
    --trial room_2_repeat_1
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
cat experiments/localisation_evaluation/data/room_2_repeat_1/navigation_events.jsonl
```

Identify the goal timestamp and terminal status receipt timestamp
for the same goal ID.

Status 2 indicates execution and status 4 indicates success.

### Evaluate the recorded trial

Replace START and END with the recorded numerical timestamps.

```bash
python3 experiments/localisation_evaluation/evaluate_trajectory.py \
    --trial room_2_repeat_1 \
    --start-time START \
    --end-time END
```

### Generate visualisations

```bash
python3 experiments/localisation_evaluation/plot_trajectory.py \
    --trial room_2_repeat_1
```

Stop the simulation and relaunch it before each additional
independent trial.

### Reproduce the existing combined analysis

```bash
python3 experiments/localisation_evaluation/summarise_trials.py
```

The combined analysis currently uses the three existing formal
Room 2 trials. Update the trial configuration in the script
if analysing newly recorded experiments.

## 15. Output files

Each trial contains raw recordings:

- trajectory.csv
- planned_paths.jsonl
- navigation_events.jsonl (formal trials)

Each evaluated trial contains:

- trajectory_metrics.csv
- summary_metrics.csv
- trajectory_comparison.png
- navigation_performance.png

Combined results are stored in:

results/combined/combined_trial_metrics.csv

Navigation outcomes are stored in:

results/combined/navigation_outcomes.csv

The navigation outcomes CSV was manually transcribed from the
original navigate_to_room terminal outputs.
Ground-truth final goal errors ranged from 21.46 cm
to 26.36 cm, with a mean of 23.60 cm across three trials.

These errors were calculated using the last recorded
Gazebo ground-truth position before navigation success.
The SLAM-estimated final goal errors were consistently
lower than the ground-truth measurements, highlighting
the influence of localisation drift on destination accuracy.
Estimated final goal error is distinct from localisation error:
it measures the distance between the estimated final position
and the requested navigation goal.

## 16. Future work

Future evaluation should include:

- Additional destinations and starting positions.
- More repeated trials.
- Static and dynamic obstacle scenarios.
- Blocked-door navigation experiments.
- Independent collision or contact measurements.
- Comparison against alternative localisation or navigation methods.
- Evaluation during autonomous exploration.
- Physical robot validation.

The existing evaluation pipeline can be reused to assess
navigation performance under these additional conditions.

## 17. Conclusion

The evaluation pipeline successfully quantified localisation,
orientation accuracy, global path deviation, obstacle clearance
and navigation repeatability.

Across three formal navigation trials, the robot achieved
a mean localisation error of 5.91 cm, a mean latest path
deviation of 4.74 cm and a mean original path deviation
of 64.88 cm.

The substantial difference between the two path deviation
measurements highlights the importance of accounting for
dynamic replanning when evaluating navigation performance.

All three navigation trials successfully reached Room 2,
with no detected footprint overlap with modelled obstacles.
However, localisation drift and continuously updated
reference paths limit the extent to which these results
can independently demonstrate controller accuracy.

All three trials successfully reached the intended destination.

Although the results demonstrate consistent performance under
the tested conditions, additional experiments are required
to establish robustness across more complex care-home scenarios.
## 18. Software validation

All four implementation scripts passed Python syntax validation.

Seven numerical unit tests were implemented and successfully passed:

- Coordinate alignment.
- Positional localisation error.
- Orientation angle wrapping.
- Obstacle clearance.
- Path-tracking error.
- Selection of updated navigation paths.
- Handling of missing navigation plans.

The stationary recording test also achieved 205 matched poses
out of 206 ground-truth samples (99.51%).

The unit tests can be reproduced using:

```bash
python3 experiments/localisation_evaluation/test_evaluate_trajectory.py
```

These tests validate the evaluation functions against known
numerical examples but do not establish the reliability of
the entire navigation system.

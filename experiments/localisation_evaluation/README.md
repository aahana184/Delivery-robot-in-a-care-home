
# Localisation and Navigation Performance Evaluation

## 1. Overview

This experiment evaluates the localisation accuracy, path deviation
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
- Assess navigation status, room entry and physical goal attainment.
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
- Ground-truth and estimated path deviation.
- Obstacle clearance.
- Mean, RMSE, standard deviation and extreme values.
- Pose matching percentage.
- Number of zero-clearance samples.
- Navigation status and final goal attainment.

### plot_trajectory.py

Generates two figures per trial:

1. Trajectory comparison showing ground truth, estimated trajectory,
   initial planned path and environmental obstacles.
2. Navigation performance showing both path deviations and obstacle
   clearance over time.

### summarise_trials.py

Aggregates a configurable number of trials and calculates the mean
and sample standard deviation across successful Nav2 trials.
Individual failed and unknown outcomes remain visible.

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
distance between a robot position and the most recently
received global navigation path within the evaluation period.

Two complementary measurements are calculated:

- Ground-truth path deviation: distance between the actual
  Gazebo robot position and the latest navigation path.
- Estimated path deviation: distance between the SLAM-estimated
  robot position and the same navigation path.

Estimated positions and navigation paths are transformed
into Gazebo world coordinates using the fixed initial alignment.

Samples without an available navigation path are excluded.
Estimated path deviation additionally requires a matched TF pose.

Both measurements use a continuously updated reference path.
Ground-truth deviation incorporates the effects of localisation
inaccuracy, while estimated deviation describes proximity to
the path within the robot's estimated coordinate system.

Neither measurement independently isolates controller accuracy,
because Nav2 repeatedly replans using its estimated position.

The initial planned path is retained for visual interpretation
only and is not used as a quantitative performance metric.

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
goal timestamp and ends when the terminal action status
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

A preliminary navigation trial was used to validate the
recording, evaluation and visualisation pipeline.

This trial was excluded from the formal combined analysis
because its evaluation period was defined differently.
Only the three formal trials are reported quantitatively below.

## 10. Formal experimental results

### 10.1 Individual trial results

| Metric | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Mean localisation error (cm) | 7.00 | 4.62 | 6.12 |
| Localisation RMSE (cm) | 9.99 | 7.18 | 9.41 |
| Maximum localisation error (cm) | 19.30 | 14.45 | 18.20 |
| Mean orientation error (deg) | 0.83 | 0.36 | 0.50 |
| Orientation RMSE (deg) | 1.23 | 0.76 | 0.84 |
| Mean ground-truth path deviation (cm) | 5.10 | 4.00 | 5.11 |
| Ground-truth path deviation RMSE (cm) | 7.33 | 6.14 | 7.53 |
| Maximum ground-truth path deviation (cm) | 20.79 | 17.30 | 20.95 |
| Mean estimated path deviation (cm) | 2.35 | 2.22 | 2.40 |
| Estimated path deviation RMSE (cm) | 2.97 | 2.80 | 3.04 |
| Maximum estimated path deviation (cm) | 9.76 | 8.80 | 9.38 |
| Mean obstacle clearance (cm) | 70.25 | 65.60 | 64.97 |
| Minimum obstacle clearance (cm) | 28.16 | 9.62 | 13.83 |
| Zero-clearance samples | 0 | 0 | 0 |
| Simulation duration (s) | 78.32 | 76.92 | 79.68 |
| Estimated final goal error (cm) | 19.59 | 19.98 | 19.46 |
| Ground-truth final goal error (cm) | 26.36 | 21.46 | 22.99 |
| Evaluated pose samples | 768 | 754 | 781 |
| Pose matching (%) | 100 | 100 | 100 |
| Nav2 reported success | Yes | Yes | Yes |
| Ground-truth room entry | Yes | Yes | Yes |
| Within physical goal tolerance | No | No | No |

### 10.2 Combined results

Values are reported as mean and sample standard deviation
across successful Nav2 trials, with equal weighting per trial.
Individual failed or unknown-status trials are retained in
the output but excluded from these performance averages.

| Metric | Mean | SD |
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
| Pose matching (%) | 100.00 | 0.00 |
| Zero-clearance samples | 0.00 | 0.00 |

- Nav2 reported success: 3/3 (100%).
- Ground-truth room entry: 3/3 (100%).
- Physical goal attainment within 20 cm: 0/3 (0%).

The lowest observed obstacle clearance was 9.62 cm.

Supporting results:
[Combined trial metrics](results/combined/combined_trial_metrics.csv).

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
available for both path deviation measurements across the three trials.

## 11. Visualisations

Each formal trial contains two figures:

1. Trajectory comparison: actual trajectory, estimated
   trajectory, initial planned path and environmental obstacles.
2. Navigation performance: ground-truth and estimated path
   deviations from the latest navigation plan, alongside
   obstacle clearance over time.

The initial planned path is included for visual reference only.

### Formal trial visualisations

- [Trial 1 trajectory](results/room_2_trial_1/trajectory_comparison.png)
- [Trial 1 performance](results/room_2_trial_1/navigation_performance.png)
- [Trial 2 trajectory](results/room_2_trial_2/trajectory_comparison.png)
- [Trial 2 performance](results/room_2_trial_2/navigation_performance.png)
- [Trial 3 trajectory](results/room_2_trial_3/trajectory_comparison.png)
- [Trial 3 performance](results/room_2_trial_3/navigation_performance.png)

## 12. Critical analysis

### Localisation accuracy

Mean positional localisation error was 5.91 cm, with a
between-trial standard deviation of 1.20 cm. Mean localisation
RMSE was 8.86 cm.

However, these aggregate measurements conceal substantial
deterioration during the later stages of navigation.

| Localisation measurement | Trial 1 | Trial 2 | Trial 3 |
|---|---:|---:|---:|
| Mean error during first 40 s (cm) | 1.37 | 0.71 | 0.85 |
| First error reaching 10 cm (s) | 52.64 | 56.99 | 55.37 |
| Final localisation error (cm) | 18.23 | 13.02 | 17.92 |

Localisation errors increased during corridor traversal and
persisted until the end of navigation in all three trials.

Limited distinctive environmental features within the corridor
may have contributed to localisation drift, although the
underlying cause was not independently isolated.

Orientation errors remained comparatively small, with a
mean error of 0.56 degrees.

### Path deviation performance

Mean ground-truth path deviation was 4.74 cm, compared
with an estimated path deviation of 2.33 cm.

The larger ground-truth deviation is consistent with
localisation inaccuracies contributing to physical
navigation deviation.

Geometric intersection checks confirmed that the initial
planned path intersected two walls in all three trials:
resident_corridor_wall_1 and service_corridor_wall_1.

This is consistent with planning through an incompletely
mapped environment, although the precise cause was not
independently verified.

Deviation from the initial path may therefore represent
necessary route adaptation rather than navigation failure.

Continuous replanning also prevents either revised path
deviation metric from independently measuring controller accuracy.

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

Nav2 reported success in all three formal trials, and
ground-truth positions confirmed that the robot entered Room 2.

However, estimated final goal error averaged 19.68 cm,
whereas ground-truth final goal error averaged 23.61 cm.

All three ground-truth final goal errors exceeded the
configured positional tolerance of 20 cm.

Consequently, successful room entry was achieved in all
three trials, but precise physical goal attainment was
not achieved in any trial.

Simulation duration averaged 78.31 seconds, with a
between-trial standard deviation of 1.38 seconds.

The small sample size prevents general conclusions about
navigation reliability.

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
- Clearance calculations apply only to the standard care_home
  geometry, not the blocked-door scenario or its trolley.
- The recorder is intended for standalone navigation trials,
  not mission launches containing unrelated navigation plans.
- Both path deviation metrics use a continuously updated
  reference path and may conceal departures from earlier plans.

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

Status 2 indicates execution, status 4 indicates success,
status 5 indicates cancellation and status 6 indicates abortion.

### Evaluate the recorded trial

Replace START and END with the recorded numerical timestamps.

```bash
python3 experiments/localisation_evaluation/evaluate_trajectory.py \
    --trial room_2_repeat_1 \
    --room room_2 \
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

Raw recordings are stored locally under data/<trial>/:

- trajectory.csv
- planned_paths.jsonl
- navigation_events.jsonl

Evaluation outputs are stored under results/<trial>/:

- trajectory_metrics.csv
- summary_metrics.csv
- trajectory_comparison.png
- navigation_performance.png

Per-trial summaries:

- [Trial 1 summary](results/room_2_trial_1/summary_metrics.csv)
- [Trial 2 summary](results/room_2_trial_2/summary_metrics.csv)
- [Trial 3 summary](results/room_2_trial_3/summary_metrics.csv)

Combined results:

- [Combined trial metrics](results/combined/combined_trial_metrics.csv)

Navigation status is extracted automatically from recorded
action events associated with the evaluation goal.

Final goal errors and room entry are calculated using the
last available trajectory sample before the terminal event.

The physical goal tolerance is 0.20 m. Estimated final
goal error is distinct from localisation error because it
measures distance to the requested navigation goal.

Recovery counts and wall-clock durations are not available
from the recorded action events and are excluded from the
automatically generated results.

Large raw recordings and sample-level evaluation CSVs are
retained locally rather than included in the current Git tree.
Compact summary CSVs and formal trial figures are retained
to support inspection of the reported findings.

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

The evaluation pipeline can be adapted for these conditions,
provided the obstacle geometry, robot footprint, alignment
and goal configuration are updated appropriately.

## 17. Conclusion

The evaluation quantified localisation accuracy, path
deviation, obstacle clearance and navigation repeatability.

Mean localisation error was 5.91 cm, but final localisation
errors ranged from 13.02 to 18.23 cm, demonstrating
substantial deterioration during corridor traversal.

Mean ground-truth path deviation was 4.74 cm, compared
with an estimated path deviation of 2.33 cm.

Nav2 reported success in all three trials, and the robot entered Room 2 in all three trials. However, none stopped within the
20 cm physical goal tolerance.

No zero-clearance samples were observed, although this
does not independently establish collision-free operation.

These findings demonstrate the importance of independent
ground-truth evaluation rather than relying exclusively
on estimated poses or navigation success messages.

The results characterise the earlier experimental
configuration and do not validate subsequent SLAM and
Nav2 improvements.

## 18. Software validation

All four implementation scripts passed Python syntax validation.

Seven numerical unit tests were implemented and successfully passed:

- Coordinate alignment.
- Positional localisation error.
- Orientation angle wrapping.
- Obstacle clearance.
- Ground-truth and estimated path deviation.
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

### Additional validation following review

- Single-trial and four-trial aggregation tests passed.
- Failed and missing results were handled correctly.
- Synthetic navigation status tests passed.
- All seven numerical tests passed through the main tests directory.
- Empty recording warnings were added and syntax-checked.

The additional synthetic checks were executed manually.
The required evaluation dependencies were added to the
Dockerfile. A fresh container build and full repository-wide
verification have not been performed.

## Experimental configuration and version limitations

The three Room 2 navigation trials were conducted on 27 November 2026,
before PR #9 was merged. The source revision underlying the experiments
was 29daf1d, based on the simulation and navigation implementation
in c968a1f.

Subsequent updates to the SLAM and Nav2 configurations include changes
to scan matching, loop closure, rotation handling, obstacle processing
and exploration control.

The reported results therefore characterise the earlier implementation
and should not be interpreted as validation of the current main branch.
Further experiments would be required to quantify the effects of the
updated configuration on localisation and navigation performance.

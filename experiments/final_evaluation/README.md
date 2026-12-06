# Final Mapping, Exploration and Localisation Evaluation

## Experimental configuration

- Date: 6 December 2026
- Frozen version: experiments-final
- Commit: 993d4d345f67cdfec36c7ea147eedd452080e2bc
- Robot: carehome_delivery_robot
- LiDAR range: 8 m
- Environment: ROS 2 Jazzy and Gazebo Harmonic

## Mapping evaluation

Primary analysis: four missions (02-05).
Results are reported as mean +/- sample standard deviation.

| Metric | Result |
|---|---:|
| Mapping coverage | 92.70 +/- 1.99% |
| Spatial mapping RMSE | 4.81 +/- 0.71 cm |
| Occupancy classification accuracy | 95.85 +/- 0.55% |
| Occupied IoU | 0.512 +/- 0.043 |
| Free-space IoU | 0.957 +/- 0.006 |
| Corridor width MAE | 2.64 +/- 1.06 cm |

Mission 01 terminated before exploration readiness.
Mission 06 was supplementary.
Neither was included in the primary aggregate statistics.

High overall occupancy accuracy should be interpreted alongside
the lower occupied-cell IoU. Unknown cells were excluded from
occupancy classification accuracy.

## Autonomous exploration

Primary analysis: missions 02-05.

| Metric | Result |
|---|---:|
| Exploration duration | 335.78 +/- 31.98 s |
| Distance travelled | 28.45 +/- 2.59 m |
| Initial coverage | 21.51 +/- 0.52% |
| Final coverage | 92.70 +/- 1.99% |
| Coverage improvement | 71.19 +/- 1.74 percentage points |

Exploration readiness does not imply complete map coverage
or successful completion of the subsequent delivery mission.

## Localisation and navigation evaluation

Three independent Room 2 navigation trials were conducted
using fresh simulation instances and consistent starting poses.

Estimated poses were compared against Gazebo ground truth
within the recorded navigation action windows.

| Metric | Mean +/- sample SD |
|---|---:|
| Mean localisation error | 1.38 +/- 0.44 cm |
| Localisation RMSE | 1.56 +/- 0.47 cm |
| Orientation RMSE | 0.167 +/- 0.065 deg |
| Ground-truth path deviation RMSE | 2.19 +/- 0.44 cm |
| Mean obstacle clearance | 60.50 +/- 0.47 cm |
| Minimum obstacle clearance | 31.46 +/- 0.34 cm |
| Physical final goal error | 21.03 +/- 0.75 cm |
| Simulation duration | 57.07 +/- 0.61 s |
| Navigation success | 3/3 |
| Room entry | 3/3 |
| Physical goal attainment (20 cm) | 0/3 |
| Pose matching during navigation | 100% |

Recovery counts were 0, 3 and 4 across the three trials.

Despite accurate localisation and successful room entry,
none of the trials satisfied the strict physical goal tolerance.
No zero-clearance samples were observed, although sampled
clearance does not establish continuous collision-free operation.

## Reproducibility

- autonomous_mapping/: final mapping metrics and analysis scripts.
- exploration/: exploration efficiency and coverage progression.
- mission_01 to mission_06/: supplementary spatial mapping outputs.
- combined/: legacy mapping summary outputs; use autonomous_mapping
  for the primary coverage statistics.
- fatima_final_localisation/data/: compact raw localisation recordings.
- fatima_final_localisation/results/: individual and combined results,
  trajectory comparisons and navigation performance figures.

The frozen experimental source code remains unchanged.
Mapping and exploration analysis used recorded autonomous missions.
Full mission ROS bags are retained separately.

## Limitations

The small number of trials and simulated environment limit
generalisability. The updated robot configuration improved
localisation relative to historical experiments, but the
individual effects of LiDAR range and software changes
cannot be isolated through this comparison.

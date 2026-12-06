
# Final Mapping, Exploration and Localisation Evaluation

## Experimental configuration

- Date: 6 December 2026
- Frozen version: experiments-final
- Commit: 993d4d345f67cdfec36c7ea147eedd452080e2bc
- Robot: carehome_delivery_robot
- LiDAR range: 8 m
- Environment: ROS 2 Jazzy and Gazebo Harmonic

The final localisation experiments were conducted using a separate
frozen checkout (Robot-carehome-final) and a dedicated Docker
container (carehome-final), rather than the older fatima branch.
The fatima branch was subsequently used to submit the experimental
results and analysis.

Post-experiment verification confirmed:

- The separate checkout matches the experiments-final tag and
  the specified commit.
- No tracked source-code modifications were reported.
- The custom robot model specifies an 8.0 m maximum LiDAR range.
- The carehome-final container bind mount points to the separate
  frozen checkout.
- All three final localisation result directories are present
  within that checkout.

These checks provide supporting evidence of the experimental
configuration. However, the original trial metadata does not
independently record the commit hash or LiDAR range.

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

The primary analysis includes all four official missions that
reached exploration readiness, irrespective of subsequent
delivery outcomes.

Mission 01 terminated before exploration readiness.
Mission 06 was supplementary.
Neither was included in the primary aggregate statistics.

High overall occupancy accuracy should be interpreted alongside
the lower occupied-cell IoU. Unknown cells were excluded from
occupancy classification accuracy.

### Coverage calculation

The authoritative mapping coverage result is 92.70 +/- 1.99%,
calculated using the native occupancy grid within the reference
environment boundary. This is consistent with the final coverage
values obtained from the temporal exploration analysis.

The legacy reference-grid analysis produced a slightly different
coverage estimate of 92.80 +/- 2.02% due to differences in grid
representation and evaluation. Legacy outputs are retained for
reproducibility, but the 92.70% result should be used throughout
the final report.

## Autonomous exploration

Primary analysis: missions 02-05.

| Metric | Result |
|---|---:|
| Exploration duration | 335.78 +/- 31.98 s |
| Distance travelled | 28.45 +/- 2.59 m |
| Initial coverage | 21.51 +/- 0.52% |
| Final coverage | 92.70 +/- 1.99% |
| Coverage improvement | 71.19 +/- 1.74 percentage points |

### Official mission outcomes

| Mission | Exploration readiness | Full delivery mission |
|---|---|---|
| 01 | Not reached | Unsuccessful |
| 02 | Reached | Successful |
| 03 | Reached | Unsuccessful |
| 04 | Reached | Unsuccessful |
| 05 | Reached | Successful |

Four of the five official missions reached exploration readiness
(80%), whereas two completed the full delivery mission (40%).

Missions 03 and 04 reached exploration readiness but did not
successfully complete the subsequent delivery mission.

Mission 06 was supplementary and is excluded from the official
mission success rates and primary aggregate statistics.

Exploration readiness does not imply complete map coverage
or successful completion of the subsequent delivery mission.
The reported mapping and exploration statistics therefore
characterise missions that reached exploration readiness,
rather than exclusively successful full delivery missions.

## Localisation and navigation evaluation

Three independent Room 2 navigation trials were conducted
using fresh simulation instances and consistent starting poses.

Each trial consisted of a dedicated navigation task from the
initial robot position to Room 2. These were short, controlled
navigation experiments rather than complete autonomous
exploration and multi-room delivery missions.

Estimated poses were compared against Gazebo ground truth
within the recorded navigation action windows.

| Metric | Mean +/- sample SD or count |
|---|---:|
| Mean localisation error | 1.38 +/- 0.44 cm |
| Localisation RMSE | 1.56 +/- 0.47 cm |
| Orientation RMSE | 0.167 +/- 0.065 deg |
| Ground-truth path deviation RMSE | 2.19 +/- 0.44 cm |
| Mean obstacle clearance | 60.50 +/- 0.47 cm |
| Mean minimum obstacle clearance | 31.46 +/- 0.34 cm |
| Physical final goal error | 21.03 +/- 0.75 cm |
| Simulation duration | 57.07 +/- 0.61 s |
| Navigation success | 3/3 |
| Room entry | 3/3 |
| Physical goal attainment (20 cm) | 0/3 |
| Pose matching during navigation | 100% |

### Interpretation of physical goal attainment

All three trials returned successful navigation action statuses
and achieved physical entry into Room 2.

However, the independently evaluated ground-truth final goal
errors were 20.52 cm, 21.89 cm and 20.68 cm, respectively.
These exceeded the strict 20 cm physical goal tolerance by
approximately 0.52 cm, 1.89 cm and 0.68 cm.

Consequently, physical goal attainment was recorded as 0/3.
These marginal deviations should not be interpreted as complete
navigation failures, since all trials successfully entered
the intended room.

The discrepancy highlights the distinction between navigation
action success, localisation accuracy and physical stopping
precision. Goal-checking and controller tolerances may
contribute to this discrepancy, although the precise cause
was not independently established.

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

The final localisation recordings and results were generated
using the separate frozen experimental environment and subsequently
copied into the submission branch.

## Limitations

The small number of trials and simulated environment limit
generalisability.

Mapping and exploration statistics exclude the official mission
that terminated before exploration readiness. They therefore
characterise performance conditional on reaching readiness,
rather than performance across all attempted missions.

The dedicated localisation trials evaluate short-distance
navigation to one room and do not establish localisation
performance throughout complete autonomous delivery missions.

Lower localisation errors were observed with the updated robot
configuration relative to historical experiments, but the
individual effects of LiDAR range and software changes
cannot be isolated through this comparison.

Future experiments should automatically record the source commit,
robot configuration and sensor parameters in the trial metadata
to strengthen experimental traceability.

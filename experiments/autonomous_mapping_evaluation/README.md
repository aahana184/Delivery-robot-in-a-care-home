# Autonomous Exploration and Mapping Evaluation

## Objective

Evaluate the custom care-home delivery robot's autonomous exploration performance, mapping accuracy, completeness and efficiency.

## Experimental Data

- Dataset: `custom-robot-evaluation-2026-12-01/fresh-mission-1`
- Robot: `carehome_delivery_robot`
- Environment: `care_home`
- Initial condition: Unknown map
- Trials: One custom robot mission
- Source base revision: `92a52d2`

Dataset integrity was verified using SHA-256 checksums. Earlier TurtleBot3 recordings are treated as supplementary evidence.

## Methodology

- Compare the SLAM reconstruction against Gazebo ground-truth geometry using fixed startup alignment.
- Calculate mapping completeness, obstacle surface errors and occupancy agreement.
- Measure exploration duration and distance using recorded mission events and ground-truth poses.
- Evaluate coverage progression using 353 map observations.
- Exclude the subsequent delivery stage from exploration measurements.

## Key Results

| Metric | Result |
|---|---:|
| Initial coverage | 17.13% |
| Final coverage | 73.06% |
| Coverage improvement | 55.93 percentage points |
| Mean mapping error | 6.37 cm |
| Mapping RMSE | 9.15 cm |
| Occupied-space IoU | 0.3827 |
| Free-space IoU | 0.9576 |
| Classification accuracy | 95.87% |
| Exploration duration | 349.64 s |
| Distance travelled | 29.08 m |
| Successful navigation attempts | 8/26 |
| Residual frontier cells | 356 |

Exploration terminated with `READY_FOR_DELIVERY_WITH_RESIDUALS`, indicating operational delivery readiness rather than complete exploration.

## Results and Figures

- [Combined results](results/custom_robot_combined_results.csv)
- [Ground truth versus SLAM map](results/custom_robot_map_comparison.png)
- [Coverage over time](results/custom_robot_coverage_over_time.png)

## Reproduction

Place the supplied datasets in `experiments/outputs/custom_robot_evaluation/` and `experiments/outputs/autonomous_mapping/`.

Run the evaluation scripts from the repository root within the ROS 2 Jazzy development container, starting with `extract_custom_robot_map.py`, followed by the individual evaluation scripts, plotting scripts and `summarise_custom_robot_results.py`.

Raw recordings are stored separately from GitHub.

## Validation

Four automated unit tests passed. Ground-truth boundary classification and native-grid occupancy agreement were corrected following earlier mapping evaluation feedback. Numerical sensitivity checks produced unchanged coverage and distance-threshold percentages.

Run tests using:

`python3 -m unittest discover -s tests -p test_autonomous_mapping_evaluation.py -v`

## Limitations

- Only one custom robot mission was evaluated; repeatability cannot be established.
- Unknown cells are excluded from occupancy agreement metrics.
- Mapping accuracy depends on grid resolution and spatial alignment.
- Recording-time environment geometry was assumed consistent with the unchanged source geometry.
- Exploration timing is approximate, and distance may include pose fluctuations.
- Manual semantic destination labels were required.
- Exploration remained incomplete, and subsequent delivery missed the strict physical arrival tolerance.

## Conclusion

The robot achieved substantial mapping coverage and operational delivery readiness. However, incomplete exploration, limited occupied-space agreement and frequent navigation failures indicate opportunities for improvement.
# Autonomous Exploration and Mapping Evaluation

> **Historical.** These results were recorded with the 3.5 m LiDAR, before
> 5 December 2026. The final results on `experiments-final` (custom robot, 8 m
> LiDAR) are in [../final_evaluation/](../final_evaluation/README.md), whose
> mapping evaluation reuses the scripts in this folder.

## Objective

Evaluate the custom care-home delivery robot's autonomous exploration performance, mapping accuracy, completeness and efficiency.

## Experimental Data

- Dataset: `experiments/outputs/custom_robot_evaluation/fresh-mission-1` (kept outside Git, see [Reproduction](#reproduction))
- Robot: `carehome_delivery_robot`
- Environment: `care_home`
- Initial condition: Unknown map
- Trials: **One** recorded custom robot mission (n = 1)
- Recorded: 1 December 2026
- Source base revision: `92a52d2`

**This is one mission, recorded before the code was finished.** The recording was made from base `92a52d2` (merged 1 December 2026, 03:02 UTC). Later the same day commit `5cb0e10` ("Enable bounded custom-robot exploration startup", 21:22 UTC) changed how exploration and SLAM start up for the custom robot. The numbers below describe the recorded mission. They may not match what the final code does, and one run cannot show how repeatable they are.

## Methodology

- Compare the SLAM reconstruction against Gazebo ground-truth geometry using fixed startup alignment.
- Calculate mapping completeness, obstacle surface errors and occupancy agreement.
- Measure exploration duration and distance using recorded mission events and ground-truth poses.
- Evaluate coverage progression using 353 map observations.
- Exclude the subsequent delivery stage from exploration measurements.

### What each metric means

**Mapping completeness (coverage).** The denominator is the *reference floor*: the inside of the care home (9.9 m x 12.0 m between the inner faces of the outer walls, 118.8 m²) minus every interior wall, bed and counter, on a 5 cm grid. That leaves 41,904 cells = **104.76 m²**. A reference floor cell counts as observed when the final SLAM map marks it free or occupied. Completeness = observed reference floor / 104.76 m².

**Two different "unknown area" figures.** They measure different things, so they do not agree:

| Figure | Where it comes from | What it measures |
|---|---|---|
| 28.22 m² | This evaluation (`custom_robot_mapping_completeness.py`) | Reference floor the final map never observed: 104.76 - 76.54 m². It is measured against the true floor plan, so it includes floor the map never reached. |
| 17.36 m² | The robot's own readiness report at the end of exploration (`residual_unknown_m2`) | Unknown area the robot counted inside its own map at that moment. The robot does not know the true floor plan, so floor beyond the edge of its map is not counted. |

Use 28.22 m² when talking about how much of the care home was mapped. The 17.36 m² figure only shows what the robot itself believed was left.

**Mapping error.** For each occupied cell in the SLAM map: the *distance from each mapped wall cell to the nearest true surface*. This is **one-directional**. It asks "is what the robot drew in the right place?" It does not ask "did the robot draw everything?" A wall that was never mapped adds no cells, so it costs nothing. Six of the 19 ground-truth objects have no mapped cell nearest to them at all (the east wall, both room partitions and all three beds), and none of that shows up in the error.

**Occupancy agreement (IoU, precision, recall).** Each SLAM cell is compared with the ground truth at the cell's own centre. Unknown cells are left out.

- *Precision*: of the cells the map calls occupied, the share that are truly inside an obstacle.
- *Recall*: of the truly occupied cells that the map has an opinion about, the share it calls occupied.
- *Occupied-space IoU*: TP / (TP + FP + FN).

## Key Results

| Metric | Result |
|---|---:|
| Initial coverage | 17.13% |
| Final coverage | 73.06% (76.54 of 104.76 m²) |
| Coverage improvement | 55.93 percentage points |
| Mean mapping error | 6.37 cm |
| Median mapping error | 2.66 cm |
| Mapping RMSE | 9.15 cm |
| Mapped occupied cells within one cell (5 cm) of a true surface | 59.09% |
| Occupied-space IoU | 0.3827 |
| Occupied-space precision | 43.54% |
| Occupied-space recall | 75.96% |
| Free-space IoU | 0.9576 |
| Exploration duration | 349.64 s |
| Distance travelled | 29.08 m |
| Successful navigation attempts | 8/26 (see note) |
| Residual frontier cells | 356 |

Classification accuracy was 95.87%, but it is not a useful headline: 29,564 of the 31,686 compared cells are free floor that both maps agree on, so free cells dominate it. A map with no walls at all would still score about 97%. Precision and recall above describe the walls.

**Note on 8/26.** The committed figure counted every navigation result in the mission audit. `summarise_custom_robot_results.py` now counts only results whose time lies inside the exploration window (the same start and end times used for duration and distance), and lists the others separately. The committed 8/26 could **not** be recomputed, because `audit.json` is not in the repository, so it may include goals from after exploration ended. Treat it as an upper bound on the number of attempts until the script is rerun on the raw recording.

### The RMSE hides a shifted north end

The overall RMSE (9.15 cm) is an average over the whole map. Broken down by the wall or object each mapped cell is nearest to, the error is not spread evenly:

| Nearest wall or object | Mapped cells | Mean error (cm) | Max error (cm) |
|---|---:|---:|---:|
| north_wall | 140 | 24.24 | 27.77 |
| kitchen_counter | 118 | 9.78 | 27.77 |
| resident_corridor_wall_3 | 61 | 8.16 | 23.93 |
| service_corridor_wall_2 | 88 | 8.16 | 23.93 |
| nurse_kitchen_partition | 214 | 5.55 | 15.27 |
| resident_corridor_wall_2 | 120 | 5.12 | 17.93 |
| resident_corridor_wall_0 | 62 | 4.84 | 7.70 |
| west_wall | 182 | 4.64 | 27.66 |
| service_corridor_wall_0 | 79 | 4.14 | 7.66 |
| service_corridor_wall_1 | 416 | 4.07 | 7.34 |
| south_wall | 201 | 3.39 | 7.23 |
| resident_corridor_wall_1 | 115 | 2.63 | 7.34 |
| nurse_counter | 69 | 2.52 | 3.47 |

The north wall is drawn about **0.24 m** south of where it really is: all 140 of its cells are between 22.8 and 27.8 cm off. The other objects at the north end (kitchen counter, the two northern corridor walls) are also worse than the rest. The south end is good: the south wall and nurse counter are within about 3 cm on average. So the map is accurate near where the robot started and drifts towards the north, and the single RMSE figure does not show that.

This table is computed from the committed [per-cell errors](results/custom_robot_occupied_cell_errors.csv) by `summarise_cell_errors.py` and saved as [errors by object](results/custom_robot_errors_by_object.csv). Each cell is assigned to its *nearest* true object, so a badly shifted wall can be credited to a neighbour.

### Why occupied-space IoU is 0.38, and why that is close to the ceiling

The ground truth fills whole walls: a 15 cm wall is three solid cells thick, and a bed is a solid block. A lidar only sees *surfaces*, so a SLAM map draws a wall as a thin line, about one cell thick, on the face the robot could see. The inside of a wall stays unknown and is left out of the comparison.

That thin line sits right on the wall face, so each of its cells has its centre either just inside the wall (counted correct) or just outside it (counted as a false obstacle). On average that is half and half. **Even a perfect lidar map would therefore score only about 0.5 occupied-space IoU with this method**, and real maps score a little less because some surfaces are drawn two cells thick. The unit test `test_perfect_surface_map_scores_about_half` shows this on a synthetic wall. The earlier hand-driven map in `experiments/mapping_evaluation`, which missed almost no wall it looked at (recall 97.8%), scored 0.40.

So 0.38 does not mean "limited agreement". It is close to what this method gives for a good surface map. The more useful figures are:

- **59.09%** of mapped occupied cells are within one cell (5 cm) of a true surface, and 84.50% are within 10 cm.
- **Recall 75.96%**: a quarter of the wall cells the map has an opinion about are marked free. This is lower than the hand-driven map and is consistent with the shifted north end described above.

## Results and Figures

- [Combined results](results/custom_robot_combined_results.csv)
- [Mapping error by wall or object](results/custom_robot_errors_by_object.csv)
- [Ground truth versus SLAM map](results/custom_robot_map_comparison.png)
- [Coverage over time](results/custom_robot_coverage_over_time.png)

### What the 73% coverage does and does not show

- **The three delivery rooms were mostly seen only through their doorways.** In the map comparison figure, the right-hand third of the SLAM map (Rooms 1 to 3) shows only a fan of free space inside each door. The beds, the back walls of the rooms and the east wall are not mapped. Most of the missing 27% is inside the rooms the robot delivers to.
- **Coverage was flat from about 221 s.** It reached 72.2% at 221 s and gained less than one percentage point in the remaining 128 s (73.06% at 349 s). The last third of the exploration time added almost nothing to the map.
- Exploration ended with `READY_FOR_DELIVERY_WITH_RESIDUALS`. This means the robot's own check found a known-free route to each labelled destination and stopped exploring, with unexplored space explicitly left over. It is the robot's decision to hand over, **not** evidence that the map is complete or that deliveries will succeed. In this recording the delivery that followed missed the strict arrival tolerance (see Limitations).

### Supplementary file: `results/mapping_completeness.csv`

This file is **supplementary** and is not part of the custom robot result. It holds the completeness of three older recordings (29 and 30 November 2026), made with the TurtleBot3 before the custom robot was added: 96.31%, 85.56% and 73.03%. It is produced by `mapping_completeness.py` from `terminal-map.json` and `alignment.json` files under `experiments/outputs/autonomous_mapping/` (also outside Git; a fourth run that failed at startup is skipped by the script). The robot, the code and the mission rules differ from the custom robot mission, so these rows should not be compared with the 73.06% above. They are kept as a record of the earlier work and as a check that the same method works on other recordings.

### Figures

- The coverage figure was regenerated from the committed `custom_robot_coverage_over_time.csv`. Its title now names the run and says it is a single mission, and the 17.13% label no longer sits on the line.
- The map comparison figure needs the raw recording to redraw. Only the title text in `plot_custom_robot_map_comparison.py` was updated (run name and "single mission"); **the committed PNG still shows the old title** until someone with the raw data reruns the script.

## Reproduction

### What can be rerun from this repository alone

```bash
python3 experiments/autonomous_mapping_evaluation/summarise_cell_errors.py
python3 experiments/autonomous_mapping_evaluation/plot_custom_robot_coverage.py
python3 -m unittest discover -s tests -p test_autonomous_mapping_evaluation.py -v
```

These need only Python 3, NumPy and Matplotlib.

### What needs the raw recording

The raw recording and the audit files are kept outside Git by the team because of their size. Nur holds the original recording; ask Nur for a copy. Put it at exactly this path (the scripts read this folder name):

```
experiments/outputs/custom_robot_evaluation/fresh-mission-1/
```

The scripts need these files inside it:

| File | Used by |
|---|---|
| `bag/` (the MCAP recording, with topics `/map`, `/mission/state` and `/simulation/ground_truth`) | map extraction, efficiency, coverage over time |
| `offline-mission-audit.json` (mission events, including `exploration_finished`) | map extraction, efficiency, summary |
| `offline-alignment.json` (the fixed startup `world_from_map` alignment) | every map comparison |
| `audit.json` (navigation results, `terminal_results`) | summary |

`extracted_exploration_map.json` is written into the same folder by the first script.

Run these from the repository root, inside the ROS 2 Jazzy development container (the bag readers need ROS), in this order:

```bash
cd experiments/autonomous_mapping_evaluation

python3 extract_custom_robot_map.py             # 1. writes extracted_exploration_map.json
python3 custom_robot_mapping_completeness.py    # 2.
python3 custom_robot_mapping_accuracy.py        # 3. writes the per-cell errors
python3 summarise_cell_errors.py                # 4. needs step 3
python3 custom_robot_occupancy_agreement.py     # 5.
python3 custom_robot_exploration_efficiency.py  # 6. writes the exploration start and end times
python3 custom_robot_coverage_over_time.py      # 7. needs step 6
python3 plot_custom_robot_coverage.py           # 8. needs step 7
python3 plot_custom_robot_map_comparison.py     # 9.
python3 summarise_custom_robot_results.py       # 10. needs steps 2 to 7
```

Step 6 must come before step 7: the coverage script reads the exploration start and end times that the efficiency script writes.

The robot name written to the results is read from the recording's own files when they store it. If they do not, pass `--robot NAME` to steps 1, 2 and 10; without it the name defaults to `carehome_delivery_robot`.

The supplementary `mapping_completeness.csv` is regenerated with `python3 mapping_completeness.py` and needs the older recordings under `experiments/outputs/autonomous_mapping/`.

## Validation

- Unit tests cover the wall-edge rule, the reference floor area, coverage, the distance-to-surface calculation, RMSE and the 5/10/15 cm thresholds, the confusion matrix and IoU, the distance and duration calculation, the exploration-only goal count and the robot name lookup. They use small made-up inputs with known answers. One test also checks that the committed per-cell error file reproduces the committed accuracy summary.
- Ground-truth boundary classification and native-grid occupancy agreement were corrected following earlier mapping evaluation feedback.
- No checksum file is committed, so the integrity of the raw dataset **cannot be verified from this repository**. An earlier version of this page said the dataset was "verified using SHA-256 checksums" and that "numerical sensitivity checks" were run; neither the checksums nor a script for those checks is in the repository, so those statements have been removed.

### What was recomputed for this revision (5 December 2026)

Recomputed from committed files: the per-object error table, the "within one cell" share (both from the per-cell CSV), the coverage plateau times (from the coverage CSV) and the coverage figure. Not recomputed, because they need the raw recording: every other number in Key Results, the map comparison PNG and `custom_robot_combined_results.csv`. Those are unchanged from the original evaluation.

Run tests using:

`python3 -m unittest discover -s tests -p test_autonomous_mapping_evaluation.py -v`

## Limitations

- Only one custom robot mission was evaluated (n = 1); repeatability cannot be established.
- The mission was recorded before the same-day exploration and SLAM start-up change (`5cb0e10`), so it may not represent the final code.
- The mapping error is one-directional: unmapped walls and objects cost nothing.
- Unknown cells are excluded from occupancy agreement metrics.
- Occupied-space IoU is capped near 0.5 for any lidar map by the method itself (solid ground truth against surface-only maps).
- Mapping accuracy depends on grid resolution and spatial alignment. The alignment is fixed at startup, so later SLAM drift appears as mapping error (the north end).
- Recording-time environment geometry was assumed consistent with the unchanged source geometry.
- Exploration timing is approximate, and distance may include pose fluctuations.
- The 8/26 navigation figure could not be recomputed and may include goals from after exploration.
- Manual semantic destination labels were required.
- Exploration remained incomplete, and subsequent delivery missed the strict physical arrival tolerance.

## Conclusion

In this one recorded mission the robot mapped 73% of the reference floor in under six minutes and then handed over to delivery by its own readiness rule. The corridor, nurse station and kitchen were mapped; the three delivery rooms were seen mostly through their doorways. The mapped walls are within one cell of the truth for 59% of cells and accurate at the south end, but the north end of the map is about 0.24 m off. Occupied-space agreement (IoU 0.38) is close to the ceiling of this method for a lidar map. Only 8 of 26 recorded navigation attempts succeeded and coverage stopped growing after about 221 s, so exploration efficiency and map drift are the main things to improve. A single run before the final code cannot show how typical these results are.

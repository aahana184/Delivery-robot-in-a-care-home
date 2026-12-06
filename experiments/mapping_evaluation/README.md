# Mapping Accuracy Evaluation

> **Historical.** This is the preliminary pipeline check on older code.
> The final results on `experiments-final` (custom robot, 8 m LiDAR) are in
> [../final_evaluation/](../final_evaluation/README.md).

## 1. Aim

The aim of this evaluation is to quantitatively assess the
accuracy and completeness of the SLAM-generated occupancy
grid map against the ground-truth geometry of the simulated
care-home environment.

The evaluation focuses on four main performance measures:

- Mapping accuracy
- Mapping completeness
- Occupancy agreement
- Corridor dimension accuracy

These measures assess the reliability of the reconstructed
environment for subsequent robot localisation, navigation
and autonomous exploration.

## 2. Experimental Setup

The evaluation was conducted using:

- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot3
- LiDAR-based environmental sensing
- SLAM Toolbox
- RViz2
- Python
- VS Code and Docker

The occupancy grid map has a resolution of 0.05 metres
per pixel.

The preliminary experiment involved manually controlling
the robot through part of the care-home environment while
SLAM Toolbox reconstructed the surrounding environment
using LiDAR measurements.

This preliminary experiment was designed to develop and
validate the evaluation pipeline before conducting formal
repeated experiments.

## 3. Ground-Truth Extraction

The ground-truth geometry was extracted directly from
the care-home SDF model.

A Python script was developed to extract the positions,
dimensions and boundaries of physical obstacles.

The extracted geometry included:

- 14 walls and internal partitions
- 3 beds
- 2 counters

The floor and visual-only elements were excluded from
the obstacle geometry.

The extracted information was saved in a CSV file and
used to generate a two-dimensional ground-truth map.

This provides an independent reference against which
the SLAM-generated map can be evaluated.

## 4. Coordinate Alignment

The SLAM map and Gazebo environment use different
coordinate reference frames.

The robot's initial position in the Gazebo environment
was defined as:

- X = -3.1 m
- Y = -4.0 m
- Yaw = 0 degrees

These initial position offsets were applied to align
the SLAM map with the ground-truth environment.

The alignment assumption was checked using a fresh,
stationary simulation by comparing the ROS 2
map-to-base_footprint transform with the robot's
ground-truth Gazebo pose.

This supported the initial translation offsets for
the current simulation configuration.

## 5. Evaluation Methodology

### 5.1 Mapping Accuracy

Mapping accuracy was evaluated by calculating the
distance between each occupied SLAM map cell centre
and the nearest ground-truth obstacle surface.

The following metrics were calculated:

- Mean absolute distance error
- Median distance error
- Root mean square error (RMSE)
- Standard deviation
- Maximum error
- Percentage of occupied cells within 5 cm
- Percentage of occupied cells within 10 cm
- Percentage of occupied cells within 15 cm

A histogram was generated to visualise the distribution
of mapping errors.

A spatial error map was also generated to identify
locations with larger reconstruction errors.

### 5.2 Mapping Completeness

Mapping completeness was evaluated by determining
the proportion of the ground-truth free floor area
that had been observed by the SLAM system.

Ground-truth obstacles were excluded from the
reference floor area.

SLAM cells classified as either free or occupied
were considered observed. Unknown cells were
considered unobserved.

Mapping completeness was calculated as:

Mapping completeness (%) =
(Observed floor area / Total reference floor area) x 100

A spatial coverage map and a bar chart were generated
to visualise observed and unexplored areas.

This metric measures observation coverage rather
than the correctness of the observed classifications.

### 5.3 Occupancy Agreement

Occupancy agreement was evaluated by comparing the
SLAM occupancy grid against the ground-truth obstacle
geometry.

Cells were classified as:

- True positive: correctly classified as occupied
- True negative: correctly classified as free
- False positive: free space classified as occupied
- False negative: occupied space classified as free

Unknown SLAM cells were excluded from this comparison.

The comparison is made on the SLAM map's own cells: each
map cell is used once and is compared with the ground truth
at the cell's own centre. A cell counts as a ground-truth
obstacle when its centre is inside one, where the lower
edges of an obstacle count as inside and the upper edges
as outside (the same rule as
`autonomous_mapping_evaluation/ground_truth_grid.py`), so a
15 cm wall is always exactly three cells thick.

The following metrics were calculated:

- Occupied-space Intersection over Union (IoU)
- Free-space Intersection over Union (IoU)
- Mean IoU
- Classification accuracy
- Occupied-space precision
- Occupied-space recall

A confusion matrix and spatial classification map
were generated to visualise agreement and disagreement
between the SLAM map and ground truth.

### 5.4 Corridor Dimension Accuracy

Corridor dimension accuracy was evaluated by comparing
the reconstructed corridor width against its actual
ground-truth width.

Measurements were sampled at 0.25 m intervals along
the corridor.

Measurement locations were excluded where continuous
opposing walls were unavailable, including locations
near doorways and wall boundaries.

A measurement was considered successful when both
corridor boundaries could be identified and the
intervening cells were classified as free.

The width is measured between the centres of the innermost
occupied cells on the two sides. A lidar hit only shows that
the wall face is somewhere inside that cell, so the cell
centre is the fair estimate of where the face is.

The following metrics were calculated:

- Measurement availability
- Mean reconstructed corridor width
- Mean signed error
- Mean absolute error
- Root mean square error
- Maximum absolute error
- Mean percentage error

## 6. Preliminary Results

The preliminary SLAM map contained 979 occupied cells.

### Mapping Accuracy

| Metric | Result |
|---|---:|
| Mean error | 3.24 cm |
| Median error | 2.50 cm |
| RMSE | 5.99 cm |
| Standard deviation | 5.05 cm |
| Maximum error | 42.50 cm |
| Within 5 cm | 65.99% |
| Within 10 cm | 96.63% |
| Within 15 cm | 97.34% |

Most reconstructed occupied cells were located close
to ground-truth obstacle surfaces.

However, larger errors were identified near some
corridor wall boundaries and doorway regions.

### Mapping Completeness

| Metric | Result |
|---|---:|
| Total reference floor area | 104.76 m² |
| Observed floor area | 27.65 m² |
| Unexplored floor area | 77.11 m² |
| Mapping completeness | 26.39% |
| Unexplored environment | 73.61% |

The relatively low completeness reflects the limited
exploration undertaken during the preliminary
experiment.

### Occupancy Agreement

| Metric | Result |
|---|---:|
| True positives | 396 |
| True negatives | 10,476 |
| False positives | 583 |
| False negatives | 9 |
| Evaluated cells | 11,464 |
| Unknown cells excluded | 38,720 |
| Occupied-space IoU | 0.4008 |
| Free-space IoU | 0.9465 |
| Mean IoU | 0.6737 |
| Classification accuracy | 94.84% |
| Occupied-space precision | 40.45% |
| Occupied-space recall | 97.78% |

Free-space agreement was substantially higher than
occupied-space agreement.

The high overall classification accuracy should be
interpreted alongside the imbalance between free
and occupied cells.

The 97.78% occupied-space recall applies only to
evaluated cells and does not demonstrate that all
obstacles in the environment were detected. Nine wall
cells that the map marks as free are counted as missed.
(An earlier version of this page reported 100%; see
"Corrections of 5 December 2026" below.)

The low precision and IoU are mostly an effect of the
method, not of bad mapping. The ground truth fills whole
walls, while a lidar map draws only the thin surface it
can see, and the inside of a wall stays unknown. About half
of those surface cells have their centre just outside the
wall and are counted as false obstacles, so even a perfect
lidar map scores only about 0.5 occupied-space IoU here.
With this map's alignment the cell centres also sit exactly
on the wall faces in X, so a face on the upper side of a
wall is counted as outside it.

### Corridor Dimension Accuracy

| Metric | Result |
|---|---:|
| Eligible measurement locations | 26 |
| Successful measurements | 13 |
| Measurement availability | 50% |
| Actual corridor width | 2.40 m |
| Mean reconstructed width | 2.35 m |
| Mean signed error | -5.00 cm |
| Mean absolute error | 5.00 cm |
| RMSE | 5.00 cm |
| Mean percentage error | 2.08% |

The reconstructed corridor width was 5 cm (one map cell)
narrower than the true width at every successfully
measured location in this preliminary map.

An earlier version of this page reported an underestimate
of 10 cm. Half of that was caused by the measurement
itself: it measured to the corridor-side edge of the wall
cells, which makes any corridor look one cell too narrow.
Measured between cell centres, the remaining difference
is a single cell, which is the smallest difference a 5 cm
grid can show. It should be read as "correct to within the
map resolution", not as a measured SLAM error.

## 7. Python Scripts

| Script | Purpose |
|---|---|
| extract_ground_truth.py | Extracts obstacle geometry from the SDF model |
| plot_ground_truth.py | Generates the ground-truth map |
| plot_slam_map.py | Visualises the SLAM occupancy grid |
| compare_maps.py | Overlays the SLAM map and ground-truth geometry |
| mapping_accuracy.py | Calculates obstacle surface distance errors |
| mapping_completeness.py | Calculates environmental observation coverage |
| occupancy_agreement.py | Calculates occupancy classification metrics |
| dimension_accuracy.py | Evaluates corridor width reconstruction |
| evaluation_config.py | Provides configurable map inputs, output directories and coordinate offsets |
| grid_utils.py | Shared grid helpers: coordinate to cell index, SLAM-aligned cells, corridor width |
| test_mapping_accuracy.py | Tests the obstacle surface distance calculation |
| test_grid_utils.py | Tests the coordinate to cell index conversion |

## 8. Software Validation

### Coordinate Alignment Validation

A fresh stationary simulation was used to check
the relationship between the SLAM coordinate frame
and the Gazebo world coordinate frame.

The observed initial robot pose supported the
translation offsets used in the evaluation.

### Unit Testing

Five test cases were implemented to validate the
distance-to-obstacle-surface calculation.

The tests included:

- A point located directly on an obstacle boundary
- A point located 10 cm outside an obstacle
- A point located 20 cm outside an obstacle
- A point located inside an obstacle
- A point located diagonally from an obstacle corner

All five test cases passed.

### Regression Testing

The evaluation scripts were modified to accept
different input maps and separate output directories.

All six map-dependent scripts were successfully
executed after modification.

The six generated CSV files were compared against
the original preliminary results.

All six CSV files were identical to the original
files, confirming that the modifications preserved
the existing numerical outputs for the preliminary map.

## 9. Running the Evaluation

The offline evaluation scripts require:

- Python 3
- NumPy
- Matplotlib
- PyYAML
- Pillow

Run the following commands from the repository root.

### Extract and Visualise Ground Truth

```bash
python3 experiments/mapping_evaluation/extract_ground_truth.py

python3 experiments/mapping_evaluation/plot_ground_truth.py
```

### Evaluate a SLAM Map

Place the SLAM map YAML and associated PGM image
inside the maps directory.

For example:

```bash
python3 experiments/mapping_evaluation/mapping_accuracy.py \
    --map preliminary_slam_map.yaml \
    --output preliminary_trial
```

### Run All Map Evaluation Scripts

```bash
for script in plot_slam_map compare_maps mapping_accuracy mapping_completeness occupancy_agreement dimension_accuracy
do
    python3 "experiments/mapping_evaluation/${script}.py" \
        --map preliminary_slam_map.yaml \
        --output preliminary_trial || break
done
```

The generated results will be saved in:

results/preliminary_trial/

Different output directory names should be used for
each experiment to avoid overwriting previous results.

### Run the Unit Tests

```bash
python3 -m unittest discover -s tests -p test_mapping_evaluation.py -v
```

This runs both self-test scripts in this folder
(`test_mapping_accuracy.py` and `test_grid_utils.py`) and
the tests for the grid helpers. It is also part of the
project's normal `python3 -m unittest discover -s tests`.
The two scripts can still be run on their own:

```bash
python3 experiments/mapping_evaluation/test_mapping_accuracy.py
python3 experiments/mapping_evaluation/test_grid_utils.py
```

## 10. Limitations

The following limitations should be considered when
interpreting the preliminary results:

- Only one preliminary mapping experiment was evaluated.
- The environment was not fully explored.
- The robot was manually controlled rather than using
  autonomous exploration.
- The occupancy grid resolution limits measurement
  precision.
- Mapping accuracy measures detected obstacle surfaces
  and does not directly penalise missing obstacles.
- Unknown cells are excluded from occupancy agreement.
- Occupancy agreement is sensitive to coordinate alignment
  and differences between surface-based SLAM observations
  and solid ground-truth obstacle geometry.
- The initial alignment was validated in a separate fresh
  simulation rather than recorded during the original trial.
- The dimension evaluation currently focuses on corridor
  width rather than complete room dimensions.
- Unit testing validates the obstacle distance function,
  the grid helpers and the corridor width measurement
  rather than every evaluation calculation.
- Occupied-space IoU and precision are capped near 0.5 for
  any lidar map, because solid ground-truth walls are
  compared with surface-only SLAM walls.
- The evaluation assumes the current care-home geometry
  and an axis-aligned coordinate transformation.

Therefore, these preliminary results should not be
interpreted as definitive evidence of overall mapping
or autonomous exploration performance.

## 11. Future Experimental Work

The developed evaluation pipeline will be used to
conduct further controlled experiments.

Future work includes:

- Conducting repeated mapping trials
- Evaluating mapping performance after fuller exploration
- Comparing manual and autonomous exploration
- Assessing mapping performance in obstructed environments
  using the appropriate ground-truth geometry
- Evaluating room dimension accuracy
- Calculating variability across repeated experiments
- Evaluating robot localisation accuracy
- Assessing autonomous exploration efficiency

The final experimental evaluation will use quantitative
performance metrics, controlled comparisons and critical
analysis of the observed limitations and failure cases.

## 12. Current Status

Completed:

- Ground-truth geometry extraction
- Ground-truth visualisation
- Preliminary SLAM map collection
- Mapping accuracy evaluation
- Mapping completeness evaluation
- Occupancy agreement evaluation
- Corridor dimension evaluation
- Coordinate alignment validation
- Obstacle distance unit testing
- Configurable evaluation scripts
- Regression testing

Outstanding:

- Formal repeated mapping experiments
- Full room dimension evaluation
- Localisation accuracy evaluation
- Autonomous exploration evaluation
- Final comparative analysis

## Evaluation Corrections and Regression Testing

Following peer review, two issues in the evaluation
pipeline were identified and corrected.

### Grid Indexing Correction

Floating-point rounding errors caused some grid cells
to be skipped or duplicated during coordinate conversion.

A shared coordinate conversion function was introduced
in `grid_utils.py` to correct numerical errors at grid
cell boundaries.

The mapping completeness, occupancy agreement and
dimension accuracy scripts were updated to use this
function. All affected results were regenerated.
(Since 5 December 2026 the completeness and occupancy
scripts use `aligned_cells` from the same file instead;
see "Corrections of 5 December 2026" below. The dimension
accuracy script still uses this function.)

Regression testing confirmed that no cells were skipped
or duplicated along either axis of the tested reference
grid.

To reproduce the tests, run:

    python3 experiments/mapping_evaluation/test_grid_utils.py

### Zero-Measurement Handling

The dimension accuracy script was updated to handle
scenarios where no valid corridor widths can be measured.

In these cases, the script now:
- Saves a summary reporting 0% measurement availability.
- Records undefined width and error metrics as N/A.
- Removes outdated corridor width plots.
- Preserves unrelated evaluation results.

The correction was validated using both the original
SLAM map and a synthetic, entirely unexplored map.

Both validation scenarios passed successfully.

The corrected numerical results reflect improvements
to the evaluation methodology rather than changes
in the robot's mapping performance.

## Corrections of 5 December 2026

Three more issues in the evaluation scripts were corrected.
The SLAM map and the ground truth are unchanged. Only the
numbers listed here were recomputed, by rerunning the
scripts on the committed map (`maps/preliminary_slam_map.*`)
and the committed ground truth
(`data/ground_truth_geometry.csv`) with the default offsets.

### Corridor width measured one cell too narrow

`dimension_accuracy.py` measured the corridor from the
corridor-side edge of the innermost wall cell on each side.
That is half a cell too far in on both sides, so every
corridor came out one cell (5 cm) too narrow. The width is
now measured between the centres of those cells
(`corridor_width_between_centres` in `grid_utils.py`).

| Metric | Before | Now |
|---|---:|---:|
| Mean reconstructed width | 2.30 m | 2.35 m |
| Mean signed error | -10.00 cm | -5.00 cm |
| RMSE | 10.00 cm | 5.00 cm |
| Mean percentage error | 4.17% | 2.08% |

The number of eligible (26) and successful (13) measurement
locations did not change.

### Obstacle edges and half-cell sampling

`occupancy_agreement.py` and `mapping_completeness.py` had
two problems:

- The scripts built their own reference grid and looked up
  the SLAM value under each reference cell. In X that grid
  sat half a cell away from the SLAM cells, so the ground
  truth and the SLAM value being compared belonged to
  points 2.5 cm apart. This is the problem that changed the
  results.
- An obstacle included both of its edges (`>=` and `<=`).
  On the old reference grid this did not change any count:
  the cell centres sat 2.5 cm away from the wall faces in
  X, and every obstacle covered the same cells with either
  edge rule. It becomes a real problem once the SLAM map's
  own cells are used (explained below the table).

Both scripts now score the SLAM map on its own cells, at
each cell's own centre (`aligned_cells` in `grid_utils.py`),
and use the shared obstacle rule from
`autonomous_mapping_evaluation/ground_truth_grid.py`. In
that rule the lower edge of an obstacle counts as inside
and the upper edge as outside. The rule also rounds away
floating-point noise first. On the old grid that noise made
`room_2_3_partition` (15 cm) four cells thick and
`nurse_kitchen_partition` (15 cm) two cells thick in the
occupancy script; both are now three cells thick.

| Metric | Before | Now |
|---|---:|---:|
| True positives | 429 | 396 |
| False positives | 550 | 583 |
| False negatives | 0 | 9 |
| True negatives | 10,485 | 10,476 |
| Occupied-space IoU | 0.4382 | 0.4008 |
| Free-space IoU | 0.9502 | 0.9465 |
| Classification accuracy | 95.20% | 94.84% |
| Occupied-space precision | 43.82% | 40.45% |
| Occupied-space recall | 100% | 97.78% |
| Observed floor area | 27.59 m² | 27.65 m² |
| Mapping completeness | 26.33% | 26.39% |

Every change in this table comes from scoring the SLAM map
on its own cells instead of on a reference grid half a cell
off. That includes the recall: the earlier 100% became
97.78% because 9 wall cells that the map shows as free are
now counted as missed. The reference floor area
(104.76 m², 41,904 cells), the number of evaluated cells
(11,464) and the number of unknown cells (38,720) did not
change.

Two extra reruns on the same committed files were used to
check which fix caused the change. Their output is not
committed.

- Old reference grid, with only the edge rule changed:
  the numbers stayed exactly as in the "Before" column
  (429 / 550 / 0 / 10,485 and 26.33% completeness). So the
  edge rule on its own changed nothing.
- SLAM map's own cells, but still with both edges included:
  the 9 missed cells already appear. So the missed cells
  come from the half-cell fix.

The new edge rule is still needed. On the SLAM map's own
cells the cell centres sit exactly on the wall faces in X.
With both edges included, a 15 cm wall would be four cells
thick instead of three. The second rerun above showed what
that does: 613 true positives and 366 false positives
instead of 396 and 583, and a reference floor of 40,900
cells instead of 41,904. With the lower edge inside and the
upper edge outside, every 15 cm wall is exactly three cells
thick.

### Self-tests now run with the project tests

`test_mapping_accuracy.py` and `test_grid_utils.py` are plain
scripts, so the project's test command never ran them.
`tests/test_mapping_evaluation.py` now runs both and adds
tests for the new grid helpers. It also runs
`occupancy_agreement.py`, `mapping_completeness.py` and
`dimension_accuracy.py` on the committed map and checks
that they write the same CSV files as the ones committed
in `results/`.

### What was not changed

The mapping accuracy results (section "Mapping Accuracy",
`mapping_accuracy_metrics.csv`, `occupied_cell_errors.csv`)
were rerun and came out identical, so they are unchanged.
The regenerated result files are the corridor, occupancy
and completeness CSV files and their figures in `results/`.
The scripts write into `results/<output name>/`; the
committed files were copied from there into `results/`.

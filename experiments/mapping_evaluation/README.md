# Mapping Accuracy Evaluation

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
| Observed floor area | 27.59 m² |
| Unexplored floor area | 77.17 m² |
| Mapping completeness | 26.33% |
| Unexplored environment | 73.67% |

The relatively low completeness reflects the limited
exploration undertaken during the preliminary
experiment.

### Occupancy Agreement

| Metric | Result |
|---|---:|
| True positives | 429 |
| True negatives | 10,485 |
| False positives | 550 |
| False negatives | 0 |
| Evaluated cells | 11,464 |
| Unknown cells excluded | 38,720 |
| Occupied-space IoU | 0.4382 |
| Free-space IoU | 0.9502 |
| Mean IoU | 0.6942 |
| Classification accuracy | 95.20% |
| Occupied-space precision | 43.82% |
| Occupied-space recall | 100% |

Free-space agreement was substantially higher than
occupied-space agreement.

The high overall classification accuracy should be
interpreted alongside the imbalance between free
and occupied cells.

The 100% occupied-space recall applies only to
evaluated cells and does not demonstrate that all
obstacles in the environment were detected.

### Corridor Dimension Accuracy

| Metric | Result |
|---|---:|
| Eligible measurement locations | 26 |
| Successful measurements | 13 |
| Measurement availability | 50% |
| Actual corridor width | 2.40 m |
| Mean reconstructed width | 2.30 m |
| Mean signed error | -10.00 cm |
| Mean absolute error | 10.00 cm |
| RMSE | 10.00 cm |
| Mean percentage error | 4.17% |

The reconstructed corridor width was consistently
underestimated by 10 cm at the successfully measured
locations in this preliminary map.

Possible contributing factors include occupancy grid
resolution, boundary discretisation and SLAM
reconstruction errors.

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
| test_mapping_accuracy.py | Tests the obstacle surface distance calculation |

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
python3 experiments/mapping_evaluation/test_mapping_accuracy.py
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
- Unit testing currently validates the obstacle distance
  function rather than every evaluation calculation.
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
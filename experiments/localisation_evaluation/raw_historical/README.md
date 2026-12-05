# Raw historical TurtleBot3 recordings

These are the raw recordings behind the historical TurtleBot3 Burger
evaluation (section 13 of `../README.md`): three formal Room 2 trials, the
preliminary Room 2 trial and the stationary test. They were recorded with an
earlier version of `record_trajectory.py`, at source revision 29daf1d. They
were added to the repository on 5 December 2026 from the team's local copy,
unchanged.

Each trial folder has `trajectory.csv` (ground-truth and estimated poses, about
10 Hz), `planned_paths.jsonl` (the `/plan` messages) and, for the formal trials,
`navigation_events.jsonl` (goal status changes).

## Recomputing the results

- **Drift table and sample count:**
  `python3 experiments/localisation_evaluation/historical_drift.py` recomputes
  the drift table and the 2303 matched samples in section 13 exactly.
  `tests/test_historical_drift.py` checks this.
- **Summary metrics:** the earlier recorder did not write `metadata.json`, which
  the current `evaluate_trajectory.py` needs to confirm the robot. To re-run it,
  copy a trial folder into `../data/<new name>/` (git-ignored) under a NEW name,
  for example `check_room_2_trial_1`, and add a `metadata.json` there containing
  `{"robot": "turtlebot3_burger"}`. Then run the evaluator with `--trial <new
  name>` and that trial's start and end times. Do not reuse the names
  `room_2_trial_1` to `room_2_trial_3`: the evaluator writes
  `../results/<trial>/summary_metrics.csv`, and those files are the committed
  historical results, which would be overwritten. These are the first ACTIVE
  (status 2) and last final status times in `navigation_events.jsonl`: trial 1
  322.822 to 401.14, trial 2 214.946 to 291.86, trial 3 153.726 to 233.41.
  Every localisation, orientation and path-deviation value in the new
  `../results/<new name>/summary_metrics.csv` then matches the committed
  `../results/room_2_trial_*/summary_metrics.csv`.
- **Obstacle clearance differs on purpose.** It comes out about 2 cm lower,
  because the current evaluator uses the configured circular TurtleBot3 footprint,
  while the committed historical results keep their original rectangular
  approximation (see section 8.4 of `../README.md`).

The raw recordings of the primary custom-robot trials (`delivery_room_2_trial_*`)
are not in this folder.

# Experiments

This folder holds the paired experiment tools and the evaluations. Jinda owns
the logger, fixed-order baseline and runner; Aahana supplies repeatable
scenarios, with Nur handling integration.

## Final autonomous missions (Nur)

The [6 December 2026 final mission evidence](final_missions/2026-12-06-nur/README.md) records five fresh end-to-end S1 attempts at `experiments-final` (`993d4d345f67cdfec36c7ea147eedd452080e2bc`): 2/5 succeeded, with all failures retained. A successful supplementary mission_06 is reported separately. These use live exploration, observed-map labels and autonomous readiness; they are separate from the delivery-only paired experiments below.

[Watch the final demonstration video — 2 minutes 55 seconds](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing). It uses genuine **mission_02** footage recorded on `experiments-final` at commit `993d4d345f67cdfec36c7ea147eedd452080e2bc`, showing 3/3 physical room arrivals. This successful demonstration is distinct from the **2/5 (40%) official full-mission success rate**; failures remain included and supplementary mission_06 stays separate. The [main README thumbnail](../README.md#demonstration-video) links to the same video folder.

## Final paired results

The [final paired results](reported/2026-12-06/README.md) are 45 matched pairs
(9 scenarios × 5 seeds, 90 Gazebo runs) on `experiments-final` with the custom
robot. None was excluded or repeated, and `metrics.py` reproduces every committed
CSV from the raw runs. Both batches (seeds 1-3, then seeds 4-5) ran one after the
other in one container, and Jinda committed the results (raw runs are outside Git).

## Final evaluation and diagnostics

- [final_evaluation/](final_evaluation/README.md): mapping and exploration on
  official missions 02-05, and three Room 2 localisation trials, all with the 8 m
  LiDAR.
- [diagnostics/2026-12-06/](diagnostics/2026-12-06/README.md): two diagnostic
  missions with a clock-lag probe; the lag they measured fits the timing-check
  stops of official missions 01 and 03 (mission 04 is not explained).

## Tools

| File | What it does |
| --- | --- |
| `ros_pair.py` | Runs matched Gazebo pairs (one `fixed_order` leg, one `adaptive` leg), one pair or a batch. |
| `run_pair.py` | Runs a deterministic mock pair without ROS. A quick check, not Gazebo evidence. |
| `metrics.py` | Turns the run logs and manifests into CSV files. |
| `plot_results.py` | Draws PNG figures from those CSV files and the run folders. |
| `scenario_input.py` | Reads and checks the scenario files. |
| `mapping_evaluation/`, `autonomous_mapping_evaluation/`, `localisation_evaluation/` | Offline evaluations against Gazebo ground truth. |


## Paired experiments

### What a pair is

A pair is two runs of one scenario with one seed: a `fixed_order` leg, then an
`adaptive` leg. Each leg starts its own Gazebo, SLAM Toolbox, Nav2, task manager
and blockage detector through `simulation/verify_navigation.sh` and
`delivery_navigation.launch.py`, then stops them.

- **Delivery only.** There is no exploration and no room labelling. The legs
  must be reported as delivery-only experiments.
- **Fresh SLAM map.** Every leg starts with an empty map. No map or SLAM graph
  is loaded.
- **Fixture room coordinates.** The goals come from
  `ros2_ws/src/carehome_navigation/config/carehome_destinations.json`. This is a
  test fixture: map-frame points worked out from the documented layout and spawn
  pose, not labelled by an operator.
- **The runner grants readiness itself.** Once the stack is up, the runner
  sends the `DELIVERING` grant to the task manager. The request sender then
  sends the scenario's requests relative to that grant.
- **Shared limits.** Both legs get the same world, robot, seed, requests and
  doorway setting. Both use the scenario's request deadline
  (`request_timeout_s`, 900 s in every scenario), at most three attempts per
  request, a 180 s limit per attempt, a 20 s blockage threshold and a 20 s
  retry cooldown. The runner sets `enforce_adaptive_attempt_timeout:=true`, so
  adaptive gets the same 180 s attempt limit as fixed order. The other values
  are the defaults of `delivery_navigation.launch.py`.
- **Run limit.** A leg ends when every request has finished and the sender has
  exited, or at the run limit: the last request's send time plus
  `request_timeout_s` plus 15 s after the grant. The 15 s lets the last
  responses arrive; the request deadline itself is unchanged.

The legacy `baseline` policy is kept for compatibility. It serves a request with
one submission and is not used in the pairs.

### How fixed_order and adaptive behave

Both controllers rank requests the same way: priority (high first), then known
path cost (low first, known costs before unknown ones), then creation time, then
request ID. In Gazebo the path costs are UNKNOWN: the fixture destinations have
no costs, and the task manager accepts static costs only in test fixtures. So in
the live runs both controllers order by priority, then creation time, then
request ID. Known costs exist only in the mocks (the mock pair runner and
`mock_destinations.json`).

Neither controller interrupts a running attempt when a more urgent request
arrives. The new request waits for the next choice.

- **`fixed_order`** freezes priority and cost at admission and keeps the request
  at the head of that order. After a failed attempt (a retryable Nav2 failure or
  the 180 s attempt limit) it waits the retry cooldown and tries the same request
  again. When its three attempts are used up, or its deadline passes, the
  request fails with a staff alert and the next one starts. It ignores the
  blockage detector.
- **`adaptive`** uses the blockage detector. When the detector has reported
  `BLOCKED` for the whole 20 s threshold, the task manager cancels the goal and
  postpones the request for the retry cooldown. It also postpones after a
  retryable Nav2 failure (such as no valid path) and after the attempt limit.
  Meanwhile it serves the highest-priority request it can. A postponed request
  keeps its priority and comes back after the cooldown. After three attempts,
  or at its deadline, it fails with a staff alert.

Fixed order logs an `admission_cost` event for each request and a `fixed_order`
event with its frozen order. In both modes, the `decision` event for each
selected request records the cost status and cost used. The actual order can
therefore be checked in the event log.

### Running the runner

Run inside the built Jazzy workspace, from the repository root:

```bash
# One pair:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 --seed 1
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s3 --seed 1
# S3 without the doorway behaviour tree in either leg:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s3 --seed 1 --no-doorway-look-first
# A batch: s1, s3 and s4 for seed 1, then for seed 2, and so on up to seed 5:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 s3 s4 --seeds 1-5
# A variant with one extra launch argument for both legs:
python3 -m experiments.ros_pair --scenario s4 --seeds 1-5 --launch-arg blockage_threshold_s:=10.0
```

| Option | What it does |
| --- | --- |
| `--scenario NAME [NAME ...]` | One or more of `s1`, `s2`, `s3`, `s3_60`, `s3_300`, `s4`, `s5`, `s6`, `s7`. Default `s1`. A name given twice is refused. |
| `--seed N` | Gazebo seed for one pair (passed to `gz sim --seed`). Default 1. |
| `--seeds ITEM [ITEM ...]` | Several seeds: single seeds (`1 2 3`), ranges with both ends included (`1-5`), or both (`1-3 7`). A range must go from low to high. A seed listed twice, also through overlapping ranges, is refused. Cannot be used with `--seed`. |
| `--doorway-look-first`, `--no-doorway-look-first` | Turn the doorway behaviour tree on or off in both legs of every pair. Default: on for the scenarios with a trolley removal (`s3`, `s3_60`, `s3_300`), off for the others. |
| `--launch-arg NAME:=VALUE` | An extra launch argument for both legs of every pair. Repeatable. It is added after the runner's own arguments and saved as `launch_args` in each manifest and batch record. |
| `--allow-dirty` | Run even though the checkout has uncommitted changes. The manifests then say `git_dirty: true`. |

`--launch-arg` rules:

- `NAME` starts with a letter or `_`, followed by letters, digits or `_`.
- `VALUE` uses only letters, digits and `_ . , / : + -`. No spaces, quotes or
  shell characters.
- These names are refused because the runner sets them itself: `world`, `gui`,
  `rviz`, `policy_mode`, `request_timeout_s`, `robot`, `doorway_look_first` and
  `enforce_adaptive_attempt_timeout`.
- A name given twice is refused. The runner does not check that the launch file
  declares the name.

Environment variables:

| Variable | Effect |
| --- | --- |
| `ROBOT` | The robot for both legs. Without it, `CAREHOME_ROBOT`, else `default_robot` in `robots.json` (the custom `carehome_delivery_robot`). An unknown name is refused. |
| `CAREHOME_GZ_RENDERING` | `egl` (default) or `display`. Saved in the manifest as `rendering`. On a VM whose headless EGL renderer fails to start the LiDAR, use `CAREHOME_GZ_RENDERING=display LIBGL_ALWAYS_SOFTWARE=1` with an active X display. |
| `CAREHOME_NAV_TEST_DOMAIN_ID` | ROS domain for the legs (default 88). A leg stops with exit status 2 if the domain is busy. |

Bad options stop the runner with exit status 2 before anything starts.

**Clean checkout.** The runner refuses to start when the checkout has
uncommitted changes, so every manifest's `git_revision` names the code that ran.
It prints a message and exits with status 2. Untracked files count; files Git
ignores (build, install, log, `experiments/outputs/`) do not. `--allow-dirty`
runs anyway with a warning. Outside a Git checkout the state cannot be read: the
runner warns and the manifests have a null `git_revision` and `git_dirty`.

### Batches

Give several scenarios, or `--seeds`, to run a batch. Each (seed, scenario) pair
runs once: every scenario for the first seed, then every scenario for the next
seed. A batch stopped early therefore has every scenario for the seeds it
finished. A failed pair does not stop the batch, but the command exits with
status 1 at the end. Ctrl-C saves the current pair as `interrupted` and stops
the batch. One scenario with one seed runs a single pair with no batch file; a
failure then stops with its error.

`experiments/outputs/batch-<id>.jsonl` gets one JSON line per pair as soon as
the pair ends:

| Field | Meaning |
| --- | --- |
| `batch_id`, `index`, `total` | The batch, and this pair's place in it. |
| `scenario`, `seed`, `robot`, `doorway_look_first`, `launch_args` | The pair's settings. |
| `pair_id`, `pair_folder` | The pair and its folder under `experiments/outputs/`. |
| `status` | `ok`, `failed` or `interrupted`. |
| `failed_stage` | The step that failed: `setup`, `fixed_order`, `adaptive`, `verify` or `metrics`; null when ok. |
| `error` | The error type and message; null when ok. |
| `wall_seconds` | Wall-clock time the pair took. |

### Checks on each leg and each pair

Each leg stops with an error unless:

- Nav2 and the delivery stack come up, and the stack is fresh (not yet ready,
  and quiescent) with exactly one task-manager event log;
- the task manager's `run_started` event shows the expected policy and the
  shared attempt limit;
- the stack is not restarted, the request sender does not fail and no request is
  rejected at admission;
- every scenario request is seen and the experiment log reports no error;
- for S2, the people walked during this run with at most 1% failed updates;
- for the S3 family, the trolley is in Gazebo before the grant, its removal is
  confirmed with `gz model --list` and the sender exits cleanly. The runner looks
  every 2 s of run time after the removal time. One failed `gz` call only gives
  "unknown"; five failed calls in a row end the leg.

After both legs, the pair check (`verify_pair`) needs exactly one manifest in
each leg folder, the right policy mode and the shared attempt limit in each, and
identical pair settings (listed under
[Pair check and code versions](#pair-check-and-code-versions)). Then the runner
runs `experiments.metrics` on the pair folder. If metrics leaves either run out,
the pair fails in its `metrics` step.

### Output layout

```text
experiments/outputs/
  batch-<id>.jsonl                 one line per pair (batches only)
  pair-<id>/
    fixed_order/
      run-<random>/events.jsonl    task-manager and adapter events
      run-<random>/manifest.json   the run manifest written by the runner
      navigation-check/launch.log  output of the leg's ros2 launch
      navigation-check/result.jsonl  standard output of the leg's runner
      people.json                  S2 only: the people walker's summary
    adaptive/                      the same files for the adaptive leg
    summary.csv  requests.csv  excluded_runs.csv  aggregate.csv  paired_differences.csv
                                   metrics of this pair alone
```

The manifest is first written as `running` right after the grant and rewritten
at the end (`all_requests_terminal`, `run_limit`, or `aborted` when the leg
failed). `events.jsonl` keeps every event except navigation feedback, of which
it keeps at most one per attempt per second. For standalone ROS event logging
outside the runner, set `CAREHOME_LOG_DIR` to an absolute folder before launch.

### Arrival check

The runner records where the robot really was when each request was first
reported `DELIVERED`. This uses the simulator's ground truth
(`/simulation/ground_truth`) for evaluation only; it never reaches SLAM, Nav2 or
the task manager.

1. Before the grant, while the robot stands at its start, the runner reads the
   robot's ground-truth world pose and its pose in the SLAM `map` frame. From
   the two it works out where the map frame sits in the world. This is saved as
   `arrival_map_origin_world` (`x`, `y`, `yaw`).
2. At each request's first `DELIVERED` status it takes the latest ground-truth
   position. It converts the room's map-frame goal from
   `carehome_destinations.json` into the world frame with that origin and
   measures the distance.
3. It checks the position against the room bounds in
   `ros2_ws/src/carehome_navigation/config/room_goals.json`
   (`evaluation_only_world_bounds`).

The manifest's `arrivals` maps each checked request ID to: `room`, `at` (the
run-clock time of that status), `x`, `y` (ground truth), `goal_x`, `goal_y` (the
goal in the world frame), `error_m` (their distance) and `inside_room`.
`inside_room` is true or false, or null when the room has no bounds. A request
without an entry was not checked: there was no ground-truth pose yet, the map
origin was unknown, or something went wrong. The first problem is saved as text
in `arrivals_error`. The arrival check never ends a run.

## Scenarios

Each scenario is one JSON file in
[`ros2_ws/src/carehome_task_manager/config/scenarios/`](../ros2_ws/src/carehome_task_manager/config/scenarios/).
It gives the world, `request_timeout_s` (900 s in all nine), the requests with
their send times in seconds after the readiness grant and, for the S3 family,
`trolley_clear_after_s`. Request IDs are `<scenario>-r1` to `-r3`. Priority 3 is
urgent.

| Scenario | World | Requests (room, priority, send time) | What it tests |
| --- | --- | --- | --- |
| `s1` | `care_home` | Room 2 P3 0 s; Room 1 P2 0 s; Room 3 P1 0 s | Clear building. Both controllers should behave the same. |
| `s2` | `care_home_people` | As `s1` | Two people walk the corridor. Short blocks should not cause reordering. |
| `s3` | `care_home_blocked` | As `s1` | Trolley in the Room 2 doorway, removed 180 s after the grant (temporary blockage). |
| `s3_60` | `care_home_blocked` | As `s1` | S3 with the trolley removed after 60 s. |
| `s3_300` | `care_home_blocked` | As `s1` | S3 with the trolley removed after 300 s. |
| `s4` | `care_home_blocked` | As `s1` | The urgent Room 2 is blocked for the whole run. |
| `s5` | `care_home` | Room 1 P2 0 s; Room 3 P2 0 s; Room 2 P3 30 s | An urgent request arrives mid-run. A control: both should pick the same order. |
| `s6` | `care_home_all_blocked` | As `s1` | All three doorways blocked; nothing can be delivered. |
| `s7` | `care_home_blocked` | Room 2 P2 0 s; Room 3 P1 0 s; Room 1 P3 30 s | An urgent request behind a blocked, lower-priority Room 2. |

### Why s7 exists

In `s1` to `s6` and the S3 variants the urgent request is always Room 2, which
is also the room blocked in the blocked worlds. So none of them can show
adaptive serving an urgent request ahead of a blocked one. `s7` puts the urgent
request on Room 1, behind a blocked lower-priority Room 2.
Both controllers start with Room 2 before the urgent request exists. Fixed order
keeps Room 2 at the head of its order until its attempts are used up, so the
urgent request waits. Adaptive puts Room 2 aside once the blockage has lasted
20 s and then picks the most urgent request it has. So `s7` is the scenario where
adaptive can reduce the urgent delay. Compare the delay of `s7-r3`.

In the mock pair the urgent delay is 186 s with adaptive and 600 s with fixed
order (`tests/test_scenario_pair.py` checks these numbers). In the mock the
blockage is seen from the first second, so adaptive puts Room 2 aside at about
20 s and starts Room 3 before the urgent request arrives. In Gazebo the robot
must first drive to the doorway before the blockage is seen. In Gazebo (6 December,
five seeds; [reported/2026-12-06](reported/2026-12-06/README.md)) adaptive delivered
the urgent request in 5 of 5 pairs (mean delay 106 s) and fixed order in 2 of 5
(about 580 s); fixed order's other three urgent requests ended in a late Nav2
transform abort (error 102).

### Why the S3 sweep exists

S3 removes the trolley 180 s after the grant. That equals fixed order's 180 s
attempt limit, so the removal can fall right at the end of a fixed-order attempt
on Room 2. The S3 result could depend on that one point.
`s3_60` and `s3_300` are the same as `s3` except for `trolley_clear_after_s`;
they show whether the result holds for an earlier and a later removal.

The mock shows one artefact here. In mock `s3_300` the blockage is seen from the
first second, so adaptive uses its three Room 2 attempts before 300 s and Room 2
fails. Fixed order's second attempt (200 s to 380 s) is still running at 300 s;
the 180 s attempt limit cancels it at 380 s, just when its trip would have
ended, and its third attempt, which starts at 400 s after the removal,
delivers. `tests/test_scenario_pair.py` records this. Gazebo attempts last
longer, so do not read the mock `s3_300` result as a prediction.

### Notes per scenario

- **S2** (`care_home_people`). Two people walk the corridor in opposite
  directions at 0.4 m/s. `delivery_navigation.launch.py` starts `people_walker`
  for this world. The people stand still until readiness is granted, then walk
  on simulation time, and a person waits while the robot is just ahead of them.
  The people have no collision shape: the LiDAR sees them, but they cannot push
  the robot, so check contact with the recorded closest distance. The runner
  stores the walker summary in the manifest under `people`. Metrics adds
  `closest_person_centre_m`, `closest_person_clearance_m` (centre distance minus
  the person radius and the robot's turning radius) and `person_waits` to
  `summary.csv`. S2 passes when `served_in_priority_order` is `True`.
- **S3 family** (`s3`, `s3_60`, `s3_300`; `care_home_blocked`). Temporary
  blockage. The request sender removes the Room 2 trolley from Gazebo
  `trolley_clear_after_s` seconds after the grant (180 s, 60 s or 300 s) and
  confirms it is gone with `gz model --list`. It makes at most three removal
  attempts, the first plus two retries 5 s apart. Its log gives the run time of
  the last attempt whose remove call Gazebo accepted, even if only a later
  attempt could confirm the trolley was gone. If a check listed the trolley again
  after that call, the log gives the time it was confirmed gone instead. Each
  time is the run time when that attempt started. Parameters: `gz_world`
  (default `carehome`) and `trolley_model` (default `doorway_trolley`). The sender
  must run with the simulator's `GZ_PARTITION`, or the `gz` call cannot reach it.
  It refuses to start a trolley scenario if it missed the grant event; it then
  exits 2 only with `exit_when_done:=true` and otherwise keeps waiting. The runner turns
  on `doorway_look_first` for these scenarios; without it SLAM keeps the old
  trolley cells and retries still see Room 2 as blocked. Each manifest records
  the scheduled removal (`trolley_clear_after_s`), the first confirmed absence
  (`trolley_absent_at`) and `room_2_delivered_after_removal`; `summary.csv`
  reports the last as `s3_room_2_after_removal`.
- **S4** (`care_home_blocked`). The urgent Room 2 is blocked for the whole run.
- **S5** (`care_home`). The urgent request arrives 30 s in. A control, because
  both controllers pick the same order.
- **S6** (`care_home_all_blocked`). All three doorways are blocked for the whole
  run, so nothing can be delivered. Fixed order retries the selected request up
  to its attempt budget. Both policies enforce the per-request deadline.
- **S7** (`care_home_blocked`). The Room 2 doorway is blocked for the whole run,
  as in S4. See [Why s7 exists](#why-s7-exists).

To record an S3-family run by hand, start the delivery stack with the scenario's
deadline and the paired runs' attempt limit (the launch default deadline is
300 s):

```bash
ros2 launch carehome_navigation delivery_navigation.launch.py world:=care_home_blocked \
  doorway_look_first:=true request_timeout_s:=900.0 enforce_adaptive_attempt_timeout:=true
```

Then check the result with
`ros2 run carehome_task_manager s3_recovery_check --ros-args -p use_sim_time:=true`
(add `-p scenario:=s3_60` or `-p scenario:=s3_300` for the other removal
times), started before readiness is granted. It passes only if every request is
delivered and Room 2 is delivered after the removal (exit 0 pass, 1 fail, 2
configuration error or the check itself crashed). It stops waiting at the
run-clock limit: grant + the scenario's `request_timeout_s` + 60 s. `timeout_s`
(default 3600 s) is a stall timer in wall-clock seconds: it ends the check only
if no new run-clock time has arrived for that long, so a slow but running
simulation is never cut off, and the wait for readiness and exploration is
covered too. Its JSON report also lists `delivery_order` and `room_2_postponed`
for the results section; they never change PASS or FAIL.

### The request sender

The paired runner starts the request sender with simulation time and applies the
scenario's `request_timeout_s` to the task manager in both legs. Standalone
delivery launches default to 300 s; the mission defaults to 900 s.

The sender only waits for delivery readiness; something else (the runner, or the
mission controller) has to grant it. To run the sender by hand, for debugging:

```bash
ros2 run carehome_task_manager request_sender --ros-args -p scenario:=s4 -p use_sim_time:=true
```

The sender:

- logs the scenario's world and `request_timeout_s` at start-up, so a mismatched
  launch shows in the log;
- refuses to start without simulation time (use `-p require_sim_time:=false`
  only with the wall-clock mock);
- refuses pending scenarios unless `-p allow_pending:=true` is set;
- warns if it starts more than 2 s after the grant and the scenario has a
  delayed request;
- logs any request the task manager rejects;
- with `-p exit_when_done:=true`, waits up to 5 s for the task manager to reply
  to every request.

Exit codes: 0 all requests sent and accepted; 1 a request was rejected or got no
reply, or the trolley removal failed after three attempts; 2 configuration error
(unknown scenario, wrong clock, pending scenario or invalid file; with
`-p exit_when_done:=true` also no grant event for a trolley scenario); 3 stopped
before all requests were sent or before the trolley removal. Codes 1 and 3 only
apply with `-p exit_when_done:=true`; without it the sender runs until stopped
and exits 0 on Ctrl-C (2 on configuration errors).

## Metrics

Let `N` count valid unique requests admitted before the shared deadline, excluding
invalid requests, duplicate transmissions and requests generated after cutoff.
`DELIVERED` means successful navigation arrival under the
[simulated-delivery convention](../docs/interfaces.md).

| Metric | Exact definition |
| --- | --- |
| Delivery success rate | `delivered / N`; report counts and denominator. If `N = 0`, report not applicable. |
| Per-request completion time | `completed_at - created_at` in run-clock seconds for completed deliveries; report unfinished counts beside completed-only summaries. |
| Whole-run task completion time | Last required delivery completion minus run start, only when every admitted request is delivered. Otherwise mark unfinished and record stop time/reason; neither zero nor cutoff is a completion time. |
| High-priority delay | Creation-to-completion seconds for priority 3 deliveries, including waiting before readiness; report distribution and number completed. If none complete, report not applicable. |
| High-priority failures | Report priority 3 `FAILED`, `REJECTED`, `CANCELLED` counts separately, plus nonterminal urgent requests at cutoff, denominator and urgent success rate. |

Right-censor unfinished requests at run stop/cutoff, retaining observed elapsed
time, state and stop reason. Terminal failure/rejection/cancellation is a separate
non-completion outcome, not a successful completion at its timestamp. Completed-only
means are conditional and cannot establish faster overall performance. Predefine
and label any capped-time penalty/horizon and retain counts; do not drop unfinished
runs or hide urgent failures behind completed-only delays.

Durations use run-clock seconds; simulation pauses do not advance them. Keep wall
runtime separate. Reset means a new run. Whole-run time includes exploration from
run start; log delivery-ready time separately. Never mix clock domains.

### Files written by experiments.metrics

```bash
python3 -m experiments.metrics --input experiments/outputs --output experiments/results
```

It reads every run with a pair ID under `--input` (default
`experiments/outputs/`) and writes these files to `--output` (default
`experiments/results/`):

- `summary.csv`: one row per valid run.
- `requests.csv`: one row per request.
- `excluded_runs.csv`: one row per run left out (`folder`, `pair_id`,
  `scenario`, `policy`, `reason`). A run is left out if it is still running, was
  aborted, had a logging error, ended with request states that differ from its
  manifest, has a malformed `arrivals` or `launch_args` entry, or has a manifest
  or event log that cannot be read. Each exclusion is also printed. The file is
  written even when empty, so an old list is never left behind.
- `aggregate.csv`: repeats of one setting summarised.
- `paired_differences.csv`: adaptive minus fixed_order for each complete pair,
  then summary rows for each setting.

The command fails (exit code 1) only when it finds no manifest or no valid run.
Counts include only events up to the run's cutoff, like the other metrics.

`summary.csv` and `requests.csv` have `world`, `robot`, `doorway_look_first` and
`seed` right after `backend`, so every later column sits four places further
right than in summaries made before these were added. The other newer columns
come at the end. Read the columns by name, not by position, and rerun
`python3 -m experiments.metrics` rather than mixing old and new CSV files. Older
output folders still work: a manifest without `robot`, `world`, `seed`,
`people`, `room_2_delivered_after_removal`, `arrivals` or `launch_args` gives
empty cells (no arrival checks, an empty variant).

### requests.csv

One row per request with its run's identity columns, then `request_id`, `room`,
`priority`, `created_at`, `admitted_at`, `state`, `terminal_at`,
`observed_seconds` (to the end, or to the cutoff if unfinished) and
`completion_seconds` (delivered requests only). The last two columns come from
the arrival check:

| Column | Meaning |
| --- | --- |
| `arrival_error_m` | Distance in metres between the robot's ground-truth position and the room goal at the first `DELIVERED` status. Empty when the request was not delivered or not checked. |
| `inside_room` | `True` or `False` from the room bounds. Empty when not checked, or when the room has no bounds. |

### summary.csv

One row per valid run: identity (`folder`, `run_id`, `pair_id`, `scenario`,
`policy`, `backend`, `world`, `robot`, `doorway_look_first`, `seed`), request
counts, success rates, completion times, urgent-request columns, the S2 people
columns, then the columns below. `variant` is always last.

| Column | Meaning |
| --- | --- |
| `last_delivery_seconds` | Readiness to the last `DELIVERED` request, even if other requests failed (for example S4 and S7); empty if nothing was delivered. |
| `all_terminal_seconds` | Readiness to the moment the last request became `DELIVERED`, `FAILED`, `REJECTED` or `CANCELLED`; empty if any request never finished. |
| `postponements` | Number of `request_postponed` events (adaptive only; fixed order retries the same request instead). |
| `cancellations` | Number of `cancellation_requested` events: navigation goals the controller asked to stop (attempt limit, persistent blockage, request deadline, lost readiness or a user cancel). |
| `goals_submitted` | Number of `goal_submitted` events: navigation attempts, retries included. |
| `staff_alerts` | Number of `staff_alert` events from the task manager and from its ROS adapter. |
| `delivery_order` | Rooms in the order they were delivered, joined with `>` (for example `room_2>room_1>room_3`); empty if nothing was delivered. |
| `served_in_priority_order` | `True` if nothing was postponed and each delivered request, when first sent to navigation, came first by priority (high to low), then creation time, then request ID, among the delivered requests already admitted; empty if nothing was delivered. |
| `s3_room_2_after_removal` | `True` only if every value of the manifest's `room_2_delivered_after_removal` is true; empty when the manifest does not have it (other scenarios, the mock and older runs). |
| `arrivals_checked` | `DELIVERED` requests with an arrival entry in the manifest. |
| `delivered_inside_room` | How many of those ended inside the destination room; empty when no checked delivery had room bounds. |
| `mean_arrival_error_m`, `max_arrival_error_m` | Distance from the goal over the checked deliveries; empty when nothing was checked. |
| `postponed_detector` | Postponements with reason `persistent_blockage`: the blockage detector reported `BLOCKED` for the whole blockage threshold, so the task manager cancelled the goal. |
| `postponed_no_path` | Postponements with reason `NO_PATH`: Nav2 aborted because its planner found no valid path (ComputePathToPose `NO_VALID_PATH`, error code 208). |
| `postponed_timeout` | Postponements with reason `attempt_timeout`: the task manager's own per-attempt timer (`attempt_timeout_s`) ran out. |
| `postponed_nav2_timeout` | Postponements with reason `NAVIGATION_TIMEOUT`: Nav2's path follower gave up (FollowPath `PATIENCE_EXCEEDED`, error code 104), which adaptive retries when the attempt timeout is enforced. |
| `postponed_other` | Every other reason (`readiness_revoked`, `path_unavailable`, ...). The five postponement columns always add up to `postponements`. |
| `first_blockage_seconds` | Readiness to the first `BLOCKED` report or the first postponement, whichever came first; empty if there was neither. Only adaptive runs record either, so it is always empty for `fixed_order` and `baseline` runs, even when the robot was blocked: an empty cell there does not mean no blockage. |
| `detector_blocked_reports` | The number of `BLOCKED` reports the task manager accepted for the goal under way. The detector sends one about every `period_s` (1 s in the Gazebo runs), so the count is roughly the seconds it said "blocked". Only adaptive runs record them: fixed_order ignores the detector, so the column is empty there. Reports the adaptive task manager ignores (for example while a goal is being cancelled) are not counted either. |
| `detector_false_alarms` | `BLOCKED` reports while going to a room that is not blocked in the run's world, so every report in `care_home` and `care_home_people`. Room 2 counts as blocked for the whole run in `care_home_blocked`, also after an S3 trolley is removed. Empty when the reports are not recorded or the world is unknown. |
| `variant` | The extra launch arguments from the manifest's `launch_args` as `name:=value` items sorted by name; empty when there are none. |

A request admitted after another request was sent to navigation does not count
against `served_in_priority_order`, so the late urgent request in S5 is not
reordering. Path cost is not used: two requests with the same priority and
creation time are compared by request ID. That matches the Gazebo runs, where
costs are unknown. In the mock, the controllers would compare the known mock
costs first.

### Compared metrics

`aggregate.csv` and `paired_differences.csv` use these twelve metrics. Which
direction is better depends on the metric:

| Metric | Better when |
| --- | --- |
| `success_rate`, `urgent_success_rate` | Higher. |
| `delivery_completion_seconds`, `last_delivery_seconds`, `all_terminal_seconds`, `urgent_mean_delay_seconds` | Lower. |
| `mean_arrival_error_m` | Lower. |
| `closest_person_centre_m` | S2 only. Higher means the robot kept further from the people. |
| `postponements`, `goals_submitted`, `cancellations`, `staff_alerts` | Neither. These are behaviour counts: they show what a controller did, not how well. |

Read the times with the success rates. `delivery_completion_seconds` needs every
request delivered. `last_delivery_seconds` can be lower because fewer requests
were delivered. `urgent_mean_delay_seconds` covers delivered urgent requests
only. When not everything can be delivered (S4, S6, S7), compare
`last_delivery_seconds` and `all_terminal_seconds`. `run_completion_seconds` in
`summary.csv` includes start-up and is not compared.

### aggregate.csv

One row per `scenario`, `policy`, `backend`, `robot`, `doorway_look_first` and
`variant`. The backend keeps mock and Gazebo runs apart. Empty values are
skipped.

| Column | Meaning |
| --- | --- |
| `n` | Number of valid runs in the group. |
| `<metric>_n` | How many of those runs had a value for the metric. |
| `<metric>_mean` | Mean of those values. |
| `<metric>_sd` | Sample standard deviation (divides by n − 1); empty with fewer than two values. |
| `<metric>_min`, `<metric>_max` | Smallest and largest value. |
| `variant` | Last column, so the older columns keep their places. |

### paired_differences.csv

A pair counts only when both runs are valid and agree on scenario, backend,
robot, doorway setting, variant, world and seed. For Gazebo runs the pair check
below must also pass. Every pair left out is printed with the reason. If one run
of a pair is left out, the other run stays in `summary.csv` and `aggregate.csv`.

| Column | Meaning |
| --- | --- |
| `row_type` | See the row types below. |
| `scenario`, `backend`, `robot`, `doorway_look_first` | The setting the pair was run with. |
| `pair_id` | The pair; empty on the summary rows. |
| `<metric>_difference` | Adaptive minus fixed_order; empty if either run has no value. On summary rows, see below. |
| `variant` | Last column. |

Row types, in this order for each setting:

| `row_type` | Meaning |
| --- | --- |
| `pair` | One complete pair. |
| `mean`, `sd` | Mean and sample standard deviation of that setting's differences. |
| `n` | Number of pairs that had a difference for the metric. |
| `adaptive_lower` | Number of pairs where the adaptive value was lower than the fixed_order value. |
| `equal` | Number of pairs where the two were equal. |
| `adaptive_higher` | Number of pairs where the adaptive value was higher. |

A pair where either value is empty is not counted, so the three count rows add
up to the `n` row. Use the table under [Compared metrics](#compared-metrics) to
read whether lower or higher is better.

### Pair check and code versions

Both Gazebo runs of a pair must have the same `pair_id`, `scenario`, `world`,
`requests`, `seed`, `detector`, `tool_versions`, `git_revision`, `git_dirty`,
`rendering`, `robot`, `doorway_look_first`, `trolley_clear_after_s`, `policy`
(apart from its mode), people walkers, delivery window (the run limit after the
grant) and `launch_args`. The runner's `verify_pair` and the metrics apply the
same check (`pair_settings` in `metrics.py`). A pair that fails it fails in its
`verify` step (a batch file lists it as failed there). Metrics leaves it out of
`paired_differences.csv`, with a note on stderr. Its two runs stay in
`summary.csv` and `aggregate.csv` like any other run.

Metrics also prints a note when one `aggregate.csv` row mixes Gazebo runs from
more than one code version, for example after a commit made part-way through a
batch. A version is the git commit plus whether the checkout had uncommitted
changes, so two different sets of uncommitted changes on one commit look the
same. Summarise one version's outputs at a time. Commit, and keep the checkout
clean, before a batch.

### Variants

A variant is a set of extra launch arguments given with `--launch-arg`, for
example `--launch-arg blockage_threshold_s:=10.0`. Both legs of every pair get
the same arguments. The manifests save them as `launch_args`, and metrics turns
them into the `variant` column. Runs with different variants get separate rows
in `aggregate.csv`, separate groups in `paired_differences.csv` and separate
groups in the figures. Plain runs have an empty variant.

## Figures

```bash
python3 -m experiments.plot_results --metrics experiments/results \
  --outputs experiments/outputs --figures experiments/results/figures
```

It reads `summary.csv` and `paired_differences.csv` from `--metrics` (default
`experiments/results`) and, for timelines, the run folders under `--outputs`
(default `experiments/outputs`). It writes PNG files to `--figures` (default
`<metrics>/figures`). It needs matplotlib, which the container image installs.

| File | What it shows |
| --- | --- |
| `results_by_scenario.png` | One panel per metric: last delivery, all requests finished, urgent delay, requests delivered (%), mean arrival error and postponements. One dot per run, the two policies side by side, a faint line joining the two runs of a pair and a short line for the mean. |
| `paired_differences.png` | Adaptive minus fixed_order for each pair, for the same metrics, with the mean and a zero line. |
| `timeline_<pair_id>.png` | One pair: the fixed_order run above the adaptive run, one row per request. It shows attempts, the blocked-and-waiting part of an attempt, queued and postponed time, when each request was created, how it ended, and a dashed line when the trolley was removed. Time is seconds after readiness. |

By default it draws a timeline for one complete pair of each of `s3`, `s4` and
`s7`: the pair with the lowest seed (then the earliest start), so the same pair
is chosen every time. `--timeline PAIR_ID ...` picks pairs by ID or unique prefix instead.
Missing optional columns and empty metrics are skipped. Variants stay apart. The
command exits with status 1 when there is nothing to plot.

## Mock pairs

`experiments.run_pair` runs a deterministic mock pair without ROS. It is a quick
check of the policies and the metrics, not Gazebo evidence.

```bash
python3 -m experiments.run_pair --scenario s7
python3 -m experiments.metrics
```

- `--scenario` takes any of the nine scenarios, or the legacy controls `clear`
  and `blocked-room-2` (the default).
- Each call writes one pair to `experiments/outputs/pair-<id>/run-*/` (no policy
  subfolders), or under `--output` or `CAREHOME_LOG_DIR`.
- `--attempt-timeout-s` sets the attempt limit (default 180 s).
- `--scenario-zip` reads the scenario from a branch ZIP instead of the checkout.

How the mock differs from Gazebo:

- A manual clock moves in 1 s steps; there is no random input and the seed is
  null.
- Path costs are known (Room 1: 2, Room 3: 5, Room 2: 10), so within a
  priority the mock orders requests by cost before creation time.
- The blocked rooms follow the world. A blocked room is reported `BLOCKED` from
  the first second of an attempt, until `trolley_clear_after_s` for the S3
  family.
- Clear trips take 50 s to Room 1, 80 s to Room 2 and 145 s to Room 3 in the
  numbered scenarios, close to clear Gazebo trips, so the removal times fall at
  about the same point of the run as in Gazebo. The legacy controls keep 5 s
  trips.
- There are no people (a mock S2 pair behaves like S1), no map persistence and
  no arrival checks. The backend is `deterministic_mock`.

For repeats, run the same pair command several times, then run
`python3 -m experiments.metrics` once: `aggregate.csv` summarises the repeats and
`paired_differences.csv` compares the two runs of each pair.

## Reproducibility

The full reproduction commands, including how to keep the reported files, are
in the top-level [README](../README.md#reproduce-the-results).

A Gazebo run manifest (`run-*/manifest.json`) has these fields:

| Field | What it holds |
| --- | --- |
| `pair_id`, `run_id` | The pair and the task-manager run. |
| `scenario`, `world`, `robot`, `seed`, `doorway_look_first` | The run's settings. |
| `requests` | The scenario's requests, as in its JSON file. |
| `trolley_clear_after_s` | The scheduled trolley removal; null without one. |
| `backend` | `gazebo_nav2`. |
| `policy` | The task manager's policy settings from its `run_started` event. |
| `detector` | The blockage detector's parameters, read from the running node. |
| `tool_versions` | The `package.xml` versions of `rclpy`, `nav2_bt_navigator`, `slam_toolbox` and `gz_sim_vendor`. |
| `ros_distro` | `ROS_DISTRO`. |
| `git_revision`, `git_dirty` | The commit, and whether the checkout had uncommitted changes. |
| `rendering` | `CAREHOME_GZ_RENDERING` (`egl` by default). |
| `launch_args` | The extra launch arguments; `{}` when none. |
| `started_at`, `ready_at`, `stopped_at` | Run-clock times of the task manager's start, the readiness grant and the end of the leg. |
| `limit_seconds`, `terminal_grace_s` | The run limit, counted from `started_at`, and its 15 s grace. |
| `stop_reason`, `final_states` | How the leg ended, and each request's last state. |
| `first_status_after_ready_s` | Seconds from the grant to each request's first status. |
| `arrivals`, `arrival_map_origin_world`, `arrivals_error` | The arrival check. |
| `people` | S2 only: the people walker's summary. |
| `trolley_absent_at`, `trolley_absence_confirmed_after_finish`, `trolley_check_failures`, `trolley_check_last_error`, `room_2_delivered_after_removal` | S3 family only: the removal check and its outcome. |
| `logging_error` | Only when the experiment log failed. |

The manifest does not copy the Nav2 parameters, the SLAM parameters, the worlds
or the robot model. They are files in the repository, so the git revision
identifies them; this is why the runner refuses a checkout with uncommitted
changes.

**Lidar range.** The manifest has no sensor field. The custom robot's lidar
range (and SLAM's matching `max_laser_range`) changed from 3.5 m to 8 m on
5 December 2026, in the commit that added
`ros2_ws/src/carehome_simulation/config/slam_robots/carehome_delivery_robot.yaml`.
A custom-robot leg whose `git_revision` contains that file ran with 8 m; an
earlier one ran with 3.5 m. The two build different SLAM maps and costmaps, so
do not pool or compare them: run both legs of every reported pair, and every
batch, on one side of the change, and state the range with the results. The
TurtleBot keeps 3.5 m. The recorded missions and the mapping and localisation
evaluations described below used the 3.5 m sensor; the final ones in
[final_missions/](final_missions/2026-12-06-nur/README.md),
[final_evaluation/](final_evaluation/README.md) and
[reported/2026-12-06/](reported/2026-12-06/README.md) used 8 m. The event log keeps
request state changes, attempt IDs, navigation results, blockage evidence and
staff alerts.

Track small fixtures, example configs, seeds and the analysis scripts.
Generated logs and manifests go to `experiments/outputs/`, CSV files and figures
to `experiments/results/` and bags to `experiments/rosbags/`; Git ignores all
three. Report repetition counts, variability and paired differences;
distinguish mocks from integrated simulation and never fabricate results.

## Recorded end-to-end missions

These runs used the full mission: exploration, manual room labels, handover and
delivery. They were recorded by hand and are separate from the paired runs.
All of them predate corridor-first frontier ranking and door look-ins
([simulation/README.md](../simulation/README.md#exploration-with-the-custom-robot)),
so a new mission's exploration order is not comparable with theirs; the paired
runs skip exploration and are unaffected.

### Shared custom-robot execution (1 December 2026)

Run inside the Jazzy/Harmonic Dev Container from the repository root. The
mission and the room labelling tool default to the custom robot
(`mission_default_robot` in
[`robots.json`](../ros2_ws/src/carehome_simulation/config/robots.json)); use
`robot:=turtlebot3_burger` (`--robot turtlebot3_burger` for the labelling tool)
for the TurtleBot. The commands below name the custom robot explicitly. Do not
load a map or saved SLAM graph. The three-scan bootstrap and subcell refinement
retain the existing safety/controller settings.

```bash
bash .devcontainer/setup.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=carehome-team-evaluation
mkdir -p experiments/outputs
export RUN="$(mktemp -d "$PWD/experiments/outputs/custom-XXXXXX")"
printf '%s\n' "$RUN"  # copy this SAME path and environment into other terminals
```

For simulation alone (stop it before starting the full mission):

```bash
ros2 launch carehome_simulation simulation.launch.py \
  world:=care_home robot:=carehome_delivery_robot gui:=true
```

For an integrated mission, start the recorder in a second sourced terminal,
before launching the mission. Ground truth below is recorder-only evaluation
input; never feed it to SLAM, Nav2 or the task manager.

```bash
ros2 bag record --use-sim-time --include-hidden-topics --storage mcap \
  -o "$RUN/bag" /clock /scan /odom /tf /tf_static /pose /map \
  /global_costmap/costmap_raw /global_costmap/costmap_raw_updates \
  /local_costmap/costmap_raw /local_costmap/costmap_raw_updates \
  /mission/events /mission/state /mission/tf_ownership \
  /mission/selection_costmap /mission/preflight_map /mission/preflight_costmap \
  /mission/preflight_path /mission/path_validation /mission/path_validation_costmap \
  /mission/validated_path /transition_controller/events /transition_controller/costmap \
  /mission/transition_state /plan /received_global_plan \
  /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state \
  /delivery/requests /delivery/events /delivery/status /delivery/ownership \
  /delivery/blockage /goal_pose /simulation/ground_truth
```

Then launch once in the first terminal:

```bash
ros2 launch carehome_navigation mission.launch.py \
  robot:=carehome_delivery_robot world:=care_home gui:=true rviz:=true \
  policy_mode:=adaptive destinations_file:="$RUN/manual-destinations.json"
```

While exploration continues, observe each actual room interior in RViz, then run
this in another sourced terminal and select **2D Goal Pose** inside that room.
Repeat for `room_2` and `room_3`; do not label the common-area/corridor opening as
a resident room. Choose a known-free interior stopping disk of at least 0.62 m.
These are manual semantic inputs, not autonomous room recognition or teleoperation.

```bash
ros2 run carehome_navigation label_destination --robot carehome_delivery_robot \
  --room room_1 --file "$RUN/manual-destinations.json"
ros2 topic echo /mission/state  # wait for DELIVERING; never grant readiness manually
```

The existing verified one-request method waits for ownership and a real receiver.
Run only after valid handover. The 0.2 s creation-time margin is transport clock
slack, not a navigation tolerance or a matched experimental request schedule.

```bash
python3 - <<'PY_REQUEST'
import uuid, time, rclpy
from rclpy.parameter import Parameter
from carehome_interfaces.msg import DeliveryRequest, DeliveryStatus, NavigationOwnership
from carehome_task_manager.node import durable_qos
rclpy.init()
n = rclpy.create_node('manual_room_request', parameter_overrides=[Parameter('use_sim_time', value=True)])
owners, replies = [], []
n.create_subscription(NavigationOwnership, '/delivery/ownership', owners.append, durable_qos())
n.create_subscription(DeliveryStatus, '/delivery/status', replies.append, durable_qos(100))
pub = n.create_publisher(DeliveryRequest, '/delivery/requests', durable_qos())
try:
    deadline = time.monotonic() + 60
    while not (owners and owners[-1].ready and owners[-1].quiescent
               and pub.get_subscription_count() and n.get_clock().now().nanoseconds):
        if time.monotonic() > deadline: raise RuntimeError('valid handover/receiver unavailable')
        rclpy.spin_once(n, timeout_sec=0.1)
    owner = owners[-1]
    origin = owner.clock_origin.sec + owner.clock_origin.nanosec / 1e9
    plan = [('room_1', 1)]  # For the obstruction trial: [('room_2', 3), ('room_1', 2), ('room_3', 1)]
    created_at = max(0., n.get_clock().now().nanoseconds / 1e9 - origin - 0.2)
    requests = [DeliveryRequest(run_id=owner.run_id, request_id='manual-' + uuid.uuid4().hex,
        destination_id=room, priority=priority, created_at=created_at) for room, priority in plan]
    for request in requests: pub.publish(request)
    deadline = time.monotonic() + 5
    while not all(any(s.request_id == request.request_id for s in replies) for request in requests):
        if time.monotonic() > deadline: raise RuntimeError('request receipt not confirmed')
        rclpy.spin_once(n, timeout_sec=0.1)
    for request in requests:
        print(request.request_id, [s.state for s in replies if s.request_id == request.request_id])
finally:
    n.destroy_node(); rclpy.try_shutdown()
PY_REQUEST
ros2 topic echo /delivery/status
```

Require matching request/attempt Nav2 success, `DELIVERED` and independent physical
arrival. Preserve failures. Save a map for **offline** evaluation while SLAM is
still active (never reload it for a fresh trial), then request safe stop. Wait for
STOPPED/quiescent before stopping launch and recorder with Ctrl+C; analyse only
after the recorder exits. Keep manual label files and the Git revision with each bag.

```bash
ros2 run nav2_map_server map_saver_cli -f "$RUN/slam" --ros-args -p use_sim_time:=true
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
ros2 bag info "$RUN/bag"  # after recording stops: inspect topics and time ranges
```

### Recorded live adaptive recovery (1–2 December 2026)

One fresh custom-robot Gazebo run used the production adaptive mission above,
with the typed `NO_VALID_PATH` retry correction, no saved map, no motion input,
and no readiness override. All three room labels were manually entered on the
observed live map during exploration. Navigation/safety parameters were unchanged;
mission defaults included a 900 s request deadline, 20 s retry cooldown and three
attempts. Paired scenarios explicitly select a 900 s request deadline; standalone delivery
launch defaults remain 300 s.

| ROS time (s) | Actual event |
| --- | --- |
| 656.752 → 657.316 → 658.416 | Matching final exploration success → residual readiness → delivery ownership |
| ~688.272 | Physical doorway trolley insertion confirmed, after handover |
| 692.424 | Room 2/P3 selected ahead of admitted Room 1/P2 and Room 3/P1 |
| 752.934 → 752.968 | Real Nav2 abort 208 (`NO_VALID_PATH`) → POSTPONED → Room 1 submitted after terminal release |
| ~758.120 | Physical removal confirmed while Room 1 active; Room 2 next eligible at 772.934 |
| 814.994 → 815.042 → 872.440 | Room 1 delivered → Room 2 attempt 2 → Room 2 delivered |
| 930.600 | Room 3 delivered; matching Nav2 success for every delivery |

All three arrivals were independently inside their physical rooms. Frozen
same-run startup alignment gave point errors at `DELIVERED`: Room 1 **0.18201 m**
(pass), Room 2 **0.24136 m** and Room 3 **0.27469 m** (both fail the unchanged
strict 0.20 m check). Room arrival and point accuracy are separate results.
The recording had at most one active navigation goal, zero live sampled 0.42 m
clearance violations (8,401 samples), and no physical body overlap in 27,932
samples. The minimum physical body-to-obstacle gap was 0.16734 m. Sampled
checks do not establish a general safety guarantee.

Readiness reported **398 frontier cells / 27.8500 m² unknown**, not COMPLETE;
exploration had 14 successful and 15 aborted goals. This run demonstrated
postponement through the explicit planner error, **not** sustained detector
`BLOCKED`: all recorded detector observations were `PROGRESS`. Historical SLAM
obstacle persistence, repeated-run reliability, temporary-blockage grace and
permanent-blockage exhaustion remain separate evaluation cases.

For reproduction, use the same launch/record/label sequence above. After genuine
DELIVERING ownership and while the robot is clear of the doorway, insert the
existing physical model in the simulator's SAME `GZ_PARTITION`:

```bash
TROLLEY_SDF="$PWD/ros2_ws/src/carehome_simulation/models/doorway_trolley/model.sdf"
gz service -s /world/carehome/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 5000 \
  --req "sdf_filename: \"$TROLLEY_SDF\", name: \"doorway_trolley\", allow_renaming: false"
```

Keep the manually labelled interior stopping area clear. Allow new sensor/map
observations, then use the request example's three-room `plan`. After a matching
terminal result and postponement, remove the trolley using the command below
while another delivery is active and Room 2 remains retry-eligible. Record actual
insertion/removal, cooldown, attempts and deadline; do not grant readiness or
inject blockage observations. Accept eventual Room 2 delivery, unlike the
permanent-blockage checker. This is a manually timed scenario. For the automated
version, run the S3 family with the [paired runner](#paired-experiments): the
request sender removes the trolley `trolley_clear_after_s` seconds after the
readiness grant (180 s in `s3`).

Raw MCAP, full event logs, manual inputs, configuration, source patch, offline
alignment and audits are retained outside Git in
`simulation/outputs/adaptive-live-2026-12-01/`. The recorder stopped cleanly but
reported one unspecified transport loss; recorded task-manager and mission event
sequences had no gaps. The collision-monitor state topic had no samples; lifecycle
activation and velocity-chain output were recorded, so no intervention is claimed. The navigation lifecycle shutdown service did
not reply within 15 s; all launch processes subsequently exited cleanly with no
abort. Portable evidence must be shared separately; GitHub contains no raw bag.

### Recorded custom-robot result and limits (1 December 2026)

One fixed-config fresh mission on 1 December 2026 reached
`READY_FOR_DELIVERY_WITH_RESIDUALS` with **356 frontiers / 17.3625 m² unknown**.
It had **8 exploration successes, 17 aborts and one 90 s deadline cancellation**.
The matching last terminal result at ROS 364.574 s preceded readiness at
365.542 s and delivery ownership at 366.158 s. Room 1 returned matching Nav2
success and `DELIVERED` at 398.476 s. Physical room arrival succeeded, but final
point error **0.20209 m failed the unchanged 0.20 m check**. All labels were manual;
a corridor association was corrected before handover and its original retained.
This was operational readiness with residuals, not COMPLETE or exhaustive mapping.

Three independent startup initialisations acquired new mapping information,
executed controller motion and stopped safely; two first goals succeeded and one
aborted after endpoint invalidation during a safe rotation. Live execution of a
refined subcell goal remains unverified. General reliability, the candidate 2 m
loop-search window and historical obstacle persistence require further evaluation.
The portable 68.6 MiB evidence bundle remains outside Git and must be shared via
the team's Drive; source publication does not upload local recordings.

### Mapping and exploration evaluation

Fatima's merged PR #5 tools accept absolute map/output paths. Use a documented
**same-run** map-to-world alignment; do not silently use the preliminary defaults.
These tools support translation-only alignment. A materially rotated map needs
Fatima's alignment support before these metrics are valid. Unknown is retained;
occupancy agreement excludes unknown and must be reported alongside coverage.

For the supplied recording, its portable evidence bundle contains
`fresh-mission-1/offline-alignment.json` (frozen startup registration at 8 s,
without later trajectory fitting). For new runs, obtain and document that
registration from recorded initial TF/ground truth **offline** first. Then:

```bash
export ALIGN_X="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["world_from_map"][0])' "$RUN/offline-alignment.json")"
export ALIGN_Y="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["world_from_map"][1])' "$RUN/offline-alignment.json")"
for tool in compare_maps mapping_accuracy mapping_completeness occupancy_agreement dimension_accuracy; do
  python3 "experiments/mapping_evaluation/$tool.py" --map "$RUN/slam.yaml" \
    --output "$RUN/mapping-metrics" --offset-x "$ALIGN_X" --offset-y "$ALIGN_Y"
done
```

Inspect `/mission/events` for goal results, attempts, typed rejections and the
actual exploration outcome. Readiness inventories frontier count and unknown
area; these are not ground-truth coverage percentages. Report final map extent
and its unknown area separately from the readiness snapshot. Preserve aborts,
cancellations, failed conditions and manual-label corrections. PR #7 added
robot-specific localisation/trajectory evaluation; it is merged now.
Its current evaluator still uses fixed `OFFSET_X/Y` and fixture `room_goals.json`
coordinates. Fatima must supply each run's alignment and actual manual destination
poses before applying its point-arrival metrics to these mission recordings.
Its unit tests check the calculations, not these inputs. The raw recordings of
its historical TurtleBot3 trials are committed in
[`localisation_evaluation/raw_historical/`](localisation_evaluation/raw_historical/README.md);
those of the primary custom-robot trials are kept locally.

## Not done

- **Matched end-to-end pairs.** The paired runs skip exploration: they use the
  fixture room coordinates and grant readiness themselves. `mission.launch.py`
  accepts `fixed_order`, but no runner drives a full mission (exploration,
  labels, handover) for both controllers.
- **Live path-cost ordering.** Live path costs are UNKNOWN, so the live
  controllers never order by path cost. The proposed live cost query in
  [docs/interfaces.md](../docs/interfaces.md#destinations-and-path-costs) is not
  built.
- **Automatic arrival checks in full missions.** The runner's arrival check
  covers the paired runs only. The mission arrivals above were measured offline
  with a frozen start-up alignment.

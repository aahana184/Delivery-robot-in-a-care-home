# Experiments

Jinda owns the logger, fixed-order baseline and runner; Aahana supplies repeatable
scenarios, with Nur handling integration. The custom-robot operational demonstration
below is available. The paired runner (`experiments/ros_pair.py`) runs matched
delivery-only Gazebo experiments for S1 to S6, one pair or a batch, including the
automated S3 trolley removal and the S2 walking people. Autonomous end-to-end pairs
and independent arrival recording remain separate evaluation work.

## Shared custom-robot execution (1 December 2026)

Run inside the Jazzy/Harmonic Dev Container from the repository root. Keep the
TurtleBot fallback (`robot:=turtlebot3_burger`); explicitly select the custom robot
for these trials. Do not load a map or saved SLAM graph. The three-scan bootstrap
and subcell refinement retain the existing safety/controller settings.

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

## Recorded live adaptive recovery (1–2 December 2026)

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
version, run S3 with the paired runner below: the request sender removes the
trolley 180 s after the readiness grant.

Raw MCAP, full event logs, manual inputs, configuration, source patch, offline
alignment and audits are retained outside Git in
`simulation/outputs/adaptive-live-2026-12-01/`. The recorder stopped cleanly but
reported one unspecified transport loss; recorded task-manager and mission event
sequences had no gaps. The collision-monitor state topic had no samples; lifecycle
activation and velocity-chain output were recorded, so no intervention is claimed. The navigation lifecycle shutdown service did
not reply within 15 s; all launch processes subsequently exited cleanly with no
abort. Portable evidence must be shared separately; GitHub contains no raw bag.

## Mapping and exploration evaluation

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
Seven numerical compatibility tests passed; that does not validate these inputs.
Its raw trials are not automatically accessible through GitHub.

## Paired experiments and obstacle scenarios

Matched delivery-only pairs compare `fixed_order` with `adaptive`; legacy
`baseline` is retained for compatibility and has different blocked-request limits.
The runner uses identical scenario deadlines, attempt limits and typed retry
failures in both legs. The S3 doorway observation option is also shared.

```bash
# Delivery-only Gazebo component pairs; no autonomous handover is exercised:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 --seed 1
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s3 --seed 1
# Isolate trolley recovery without doorway observation in either leg:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s3 --seed 1 --no-doorway-look-first
# A batch: S1, S3 and S4 for seed 1, then for seed 2, and so on up to seed 5:
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 s3 s4 --seeds 1-5
# Synthetic clock/navigation control; not Gazebo evidence:
python3 -m experiments.run_pair --scenario s1
```

Batch runs: give several scenarios, or `--seeds` with a list (`1 2 3`) or a range
(`1-5`). Each (seed, scenario) pair runs once, in that fixed order. A failed pair
does not stop the batch, but the command exits with status 1 at the end.
`experiments/outputs/batch-<id>.jsonl` gets one line per pair as it ends: scenario,
seed, pair folder, status (`ok`, `failed` or `interrupted` by Ctrl-C), the step it
failed in and the error. One scenario with one seed runs a single pair exactly as
before, with no batch file.

The runner grants readiness itself and uses fixture destinations. These pairs
must be reported as delivery-only experiments. `mission.launch.py` now accepts
`fixed_order`, but the runner does not consume genuine exploration readiness or
current manual labels, so matched end-to-end pairs are not automated. Record
physical arrival independently alongside delivery events; the runner does not
automate that evidence. Retain bags and exact configurations for evaluation,
including the original readiness epoch and obstacle timing.

Aahana's S3 removal trigger is in the request sender (it removes the trolley 180 s
after the grant), `s3_recovery_check` checks a by-hand S3 run, and the S2 people
world is `care_home_people`, moved by `people_walker`, which the delivery launch starts for that world.

## Recorded custom-robot result and limits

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

## Baseline comparison

The experimental difference is response to blockages: adaptive waiting,
postponement, reordering and retries versus a fixed-order controller using Nav2
retries. Both share navigation recovery configuration and the safety layer.

Pair runs by scenario/seed with identical world/robot versions, initial pose
conditions, fresh unknown-map startup, exploration/readiness criteria, sensor
noise, request IDs/rooms/priorities/creation times, obstacle timing, navigation
settings and run limits. Use the same request timing relative to readiness.
Neither controller receives a pre-built map or ground-truth localisation.

Both start with priority descending, known path cost ascending, creation time,
then request ID, using the [same eligibility and unknown-cost rules](../docs/interfaces.md).
For fixed batches, freeze/log the admission-time cost snapshot and initial order.
Apply identical non-blockage arrivals, nonpreemption, clock and destination
resolution rules. Cost refreshes alone must not reorder only one controller in a
clear-route run. Record actual costs/orders; matching seeds alone is insufficient.

When blocked, the baseline keeps its order until its agreed attempt budget is
exhausted. Adaptive behaviour may defer and reassess without reducing urgency.
Record each controller's budgets, timeouts, cooldowns and recovery settings.
Count one task-level attempt per navigation submission, not per Nav2 recovery;
log rejections and uncertain submissions so they cannot bypass the budget.

Use repeated paired runs for clear, temporary-blockage, persistent urgent-room
blockage, all-blocked and urgent-arrival scenarios. Fix durations, seeds and
repetitions before comparison; use clear-route runs to detect extra differences.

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

### Files written by `experiments.metrics`

`python3 -m experiments.metrics` reads every run with a pair ID under `--input`
(default `experiments/outputs/`) and writes these files to `--output` (default
`experiments/results/`):

- `summary.csv`: one row per valid run. `requests.csv`: one row per request.
- `excluded_runs.csv`: one row per run left out (`folder`, `pair_id`, `scenario`,
  `policy`, `reason`). A run is left out if it is still running, was aborted, had a
  logging error, ended with request states that differ from its manifest, or has a
  manifest or event log that cannot be read. Each exclusion is also printed. The
  command fails (exit code 1) only when no valid run is left.
- `aggregate.csv`: repeats of one setting summarised.
- `paired_differences.csv`: adaptive minus fixed_order for each complete pair,
  followed by the mean, sd and n of those differences for each setting.

If one run of a pair is left out, the other run stays in `summary.csv` and
`aggregate.csv` but not in `paired_differences.csv`. A Gazebo pair whose two
runs differ in anything the runner's pair check compares (for example the git
revision changed between the two runs) is also left out of
`paired_differences.csv`, with a note on stderr; the batch file already lists
that pair as failed in its `verify` step. Its two runs stay in `summary.csv` and
`aggregate.csv` like any other run. Metrics also prints a note when one
`aggregate.csv` row mixes Gazebo runs from more than one git commit, or clean
and changed copies of one commit (for example a commit made part-way through a
batch): summarise one version's outputs at a time. A run only records its commit
and whether the checkout had uncommitted changes, so two different sets of
uncommitted changes on one commit look the same. Commit, and keep the checkout
clean, before a batch. A pair whose run metrics had to leave
out is listed as failed in its `metrics` step. Older output folders still
work: a manifest without `robot`, `world`, `seed`, `people` or
`room_2_delivered_after_removal` gives empty cells.

`summary.csv` and `requests.csv` now have `world`, `robot`, `doorway_look_first`
and `seed` right after `backend`, so every later column sits four places further
right than in summaries made before these were added. The other new
`summary.csv` columns come at the end. Read the columns by name, not by
position, and rerun `python3 -m experiments.metrics` rather than mixing old and
new CSV files. Counts include only events up to the run's cutoff, like the other metrics.

| Column | Meaning |
| --- | --- |
| `last_delivery_seconds` | Readiness to the last `DELIVERED` request, even if other requests failed (S4, S6); empty if nothing was delivered. |
| `all_terminal_seconds` | Readiness to the moment the last request became `DELIVERED`, `FAILED`, `REJECTED` or `CANCELLED`; empty if any request never finished. |
| `postponements` | Number of `request_postponed` events (adaptive only; fixed order retries the same request instead). |
| `cancellations` | Number of `cancellation_requested` events: navigation goals the controller asked to stop (attempt limit, persistent blockage, request deadline, lost readiness or a user cancel). |
| `goals_submitted` | Number of `goal_submitted` events: navigation attempts, retries included. |
| `staff_alerts` | Number of `staff_alert` events from the task manager and from its ROS adapter. |
| `delivery_order` | Rooms in the order they were delivered, joined with `>` (for example `room_2>room_1>room_3`); empty if nothing was delivered. |
| `served_in_priority_order` | `True` if nothing was postponed and each delivered request, when first sent to navigation, came first by priority (high to low), then creation time, then request ID, among the delivered requests already admitted; empty if nothing was delivered. |
| `s3_room_2_after_removal` | `True` only if every value of the manifest's `room_2_delivered_after_removal` is true; empty when the manifest does not have it (other scenarios, the mock and older runs). |

S2 ("short blocks should not cause reordering") passes when
`served_in_priority_order` is `True`. A request admitted after another request was
sent to navigation does not count against it, so the late urgent request in S5 is
not reordering. Path cost is not used: two requests with the same priority and
creation time are compared by request ID, although the controllers break that tie
by path cost first.

`aggregate.csv` has one row per `scenario`, `policy`, `backend`, `robot` and
`doorway_look_first`. The backend keeps mock and Gazebo runs apart. Each `<metric>`
is one of `success_rate`, `delivery_completion_seconds`, `last_delivery_seconds`,
`urgent_mean_delay_seconds` and `closest_person_centre_m`. Empty values are skipped.

| Column | Meaning |
| --- | --- |
| `n` | Number of valid runs in the group. |
| `<metric>_n` | How many of those runs had a value for the metric. |
| `<metric>_mean` | Mean of those values. |
| `<metric>_sd` | Sample standard deviation (divides by n − 1); empty with fewer than two values. |
| `<metric>_min`, `<metric>_max` | Smallest and largest value. |

`paired_differences.csv` uses the same five metrics. A pair counts only when both
runs are valid and recorded the same scenario, backend, world, robot, doorway
setting and seed; every pair left out is printed with the reason.

| Column | Meaning |
| --- | --- |
| `row_type` | `pair` for one pair; the `mean`, `sd` and `n` rows after a setting's pairs summarise those pairs. |
| `scenario`, `backend`, `robot`, `doorway_look_first` | The setting the pair was run with. |
| `pair_id` | The pair; empty on `mean`, `sd` and `n` rows. |
| `<metric>_difference` | Adaptive minus fixed_order; empty if either run has no value. On `n` rows, the number of pairs that had a difference. |

## Reproducibility

Run manifests record run/controller IDs, complete policy/Nav2 configuration,
seed/request schedule, world/robot versions, Git revision and dirty state,
ROS/Nav2/SLAM/Gazebo versions, clock semantics, start/ready/stop timestamps, stop
reason, run limit and recovery/attempt settings. Retain request state transitions,
attempt IDs, navigation outcomes, blockage evidence and staff alerts.

Track small fixtures, example configs, seeds and reproduction/analysis scripts.
Generated logs/manifests/plots belong in `outputs/`, aggregates in `results/`,
and bags in `rosbags/` (all ignored). Report repetition counts, variability and
paired differences; distinguish mocks from integrated simulation and never
fabricate results.

## Running the deterministic comparison

From the repository root, run `python3 -m experiments.run_pair --scenario blocked-room-2`,
then `python3 -m experiments.metrics`. Each invocation creates a pair under
`experiments/outputs/pair-<id>/`. Metrics summarises logs with a pair ID; it
lists runs it cannot use in `excluded_runs.csv` and carries on (see [Metrics](#metrics)).
For repeats, run the same pair command several times, then run
`python3 -m experiments.metrics` once: `aggregate.csv` summarises the repeats and
`paired_differences.csv` compares the two runs of each pair.
Run a Gazebo pair in the built Jazzy workspace with
`python3 -m experiments.ros_pair --scenario s1`. Supported scenarios are S1,
S2 (walking people), S3 (temporary trolley removal), S4, S5 and S6. Each leg starts its own Gazebo and Nav2 stack with the same `--seed` (default 1).
On a VM whose headless EGL renderer fails to initialise LiDAR, use
`CAREHOME_GZ_RENDERING=display LIBGL_ALWAYS_SOFTWARE=1` with an active X display.

For S3 the Gazebo runner enables `doorway_look_first` for both legs. Override it
with `--no-doorway-look-first`. Each manifest records the robot, navigation
setting, scheduled removal and first confirmed absence of the trolley. Check
`room_2_delivered_after_removal` for the recovery outcome (`summary.csv` reports it
as `s3_room_2_after_removal`). The mock models the scheduled removal but has no
map persistence. Its numbered scenarios (S1 to S6) use trip times close to clear
Gazebo trips (about 50 s to Room 1, 80 s to Room 2 and 145 s to Room 3), so the
180 s removal falls at the same point of the run as in Gazebo; the legacy `clear`
and `blocked-room-2` controls keep 5 s trips. Mock results are still not Gazebo
evidence.

The runner allows 15 s after the scenario deadline to observe terminal responses.
The request deadline itself stays the same. Compare delivery phases using
`delivery_completion_seconds` (readiness to last delivery). The existing
`run_completion_seconds` includes startup. Both require all requests to be
delivered. When not everything can be delivered (S4, S6), compare
`last_delivery_seconds` and `all_terminal_seconds` instead. Outside a Git
checkout the revision and dirty flag are null.

Both policies in a pair enforce the same provisional 180 s limit per submission.
Adaptive can also cancel earlier on persistent blockage evidence. A
clear Room 3 trip has taken about 145 s. Set `--attempt-timeout-s` for a mock
pair or the `attempt_timeout_s` launch argument for ROS. Cancellation keeps the
navigation reservation until the goal returns a terminal result. The per-request
deadline still runs during retries and cooldowns. The mock has no random input
and records a null seed.

For standalone ROS event logging, set `CAREHOME_LOG_DIR` to an absolute output
directory before launch. The task manager saves both core and adapter events in
one JSONL file. Ordinary unit tests and demos use in-memory events.

## Scenarios and the request sender

Scenario files live in ros2_ws/src/carehome_task_manager/config/scenarios/ (S1 to S6). Each one lists the delivery requests with send times in seconds after delivery readiness, the world to use, and request_timeout_s. All scenarios use 900 s, so the third of three sequential deliveries cannot time out in a clear run.

Scenarios:

- S1, world care_home: clear run; adaptive and baseline should match.
- S2, world care_home_people: two people walk the corridor in opposite directions at 0.4 m/s; short blocks should not cause reordering. delivery_navigation.launch.py starts people_walker automatically for this world: the people stand still until readiness is granted, then walk on simulation time, and a person waits while the robot is just ahead of them. The people have no collision shape (the lidar sees them, but they cannot shove the robot), so check contact with the recorded closest distance. The runner runs S2 (python3 -m experiments.ros_pair --scenario s2), stores the walker summary in the manifest under people, and adds closest_person_centre_m, closest_person_clearance_m (centre distance minus the person radius and the robot's turning radius) and person_waits to summary.csv.
- S3, world care_home_blocked: temporary blockage; the sender removes the Room 2 trolley from Gazebo 180 s after the grant, confirms it is gone with gz model --list, and makes 3 removal attempts in total at most, the first plus 2 retries 5 s apart; its log gives the run time of the last attempt whose remove call Gazebo accepted, even if only a later attempt could confirm the trolley was gone, or the time it was confirmed gone if any check listed the trolley again after that call (each time is the run time when that attempt started) (parameters gz_world, default carehome, and trolley_model, default doorway_trolley). The sender must run with the simulator's GZ_PARTITION, or the gz call cannot reach it, and it refuses to start S3 if it missed the grant event (it then exits 2 only with exit_when_done:=true; otherwise it just keeps waiting). Record S3 with the navigation launch setting doorway_look_first:=true (off by default), e.g. ros2 launch carehome_navigation delivery_navigation.launch.py world:=care_home_blocked doorway_look_first:=true request_timeout_s:=900.0 enforce_adaptive_attempt_timeout:=true (the scenario's 900 s deadline and the paired runs' attempt limit; the launch default deadline is 300 s); without it SLAM keeps the old trolley cells and retries still see Room 2 as blocked. The paired runner records verified absence and the subsequent Room 2 delivery outcome. For a by-hand run, check the result with ros2 run carehome_task_manager s3_recovery_check --ros-args -p use_sim_time:=true, started before readiness is granted: it passes only if every request is delivered and Room 2 is delivered after the removal (exit 0 pass, 1 fail, 2 configuration error or the check itself crashed). It stops waiting at the run-clock limit grant + the scenario's request_timeout_s + 60 s (timeout_s, default 3600 s, is a stall timer in wall-clock seconds: it only ends the check if no new run-clock time has arrived for that long, so a slow but running simulation is never cut off, and the wait for readiness and exploration is covered too), and its JSON report also lists delivery_order and room_2_postponed for the results section (report only, they never change PASS or FAIL).
- S4, world care_home_blocked: urgent Room 2 blocked for the whole run.
- S5, world care_home: urgent request arrives 30 s in (a control, because both controllers pick the same order).
- S6, world care_home_all_blocked: all three doorways blocked for the whole run, so nothing can be delivered. Fixed order retries the selected request up to its attempt budget. Both policies enforce the per-request deadline.

Scenarios are meant to be run through the experiment runner (experiments/ros_pair.py), which starts the world, grants readiness, applies the scenario's request_timeout_s to the task manager for both controllers, and starts the sender with simulation time. Standalone delivery launches default to 300 s; the mission defaults to 900 s.

The sender only waits for delivery readiness; something else (the runner, or the mission controller) has to grant it. To run the sender by hand (for debugging):

    ros2 run carehome_task_manager request_sender --ros-args -p scenario:=s4 -p use_sim_time:=true

The sender:

- logs the scenario's world and request_timeout_s at start-up, so a mismatched launch shows in the log;
- refuses to start without simulation time (use -p require_sim_time:=false only with the wall-clock mock);
- refuses pending scenarios unless -p allow_pending:=true is set;
- warns if it starts more than 2 s after the grant;
- logs any request the task manager rejects;
- with -p exit_when_done:=true, waits up to 5 s for the task manager to reply to every request. 

Exit codes: 0 all requests sent and accepted; 1 a request was rejected or got no reply, or the S3 trolley removal failed after 3 attempts; 2 configuration error (unknown scenario, wrong clock, pending scenario or invalid file; with -p exit_when_done:=true also no grant event for S3); 3 stopped before all requests were sent or before the S3 trolley removal. Codes 1 and 3 only apply with -p exit_when_done:=true; without it the sender runs until stopped and exits 0 on Ctrl-C (2 on configuration errors).

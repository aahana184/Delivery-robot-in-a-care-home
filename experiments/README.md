# Experiments

Proposed protocol: Jinda owns the logger, fixed-order baseline and runner; Aahana
supplies repeatable scenarios, with Nur helping batch integration. The custom-robot
operational demonstration below is available; matched policy experiments remain
pending integration of PRs #6 and #8.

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
attempts. The paired delivery launch now also defaults to a 900 s request deadline.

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
permanent-blockage checker. This is a manually timed scenario, not Aahana's
unfinished automated removal protocol or Jinda's matched experiment runner.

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
cancellations, failed conditions and manual-label corrections. PR #7 adds
robot-specific localisation/trajectory evaluation; it is not merged yet.
Its current evaluator still uses fixed `OFFSET_X/Y` and fixture `room_goals.json`
coordinates. Fatima must supply each run's alignment and actual manual destination
poses before applying its point-arrival metrics to these mission recordings.
Seven numerical compatibility tests passed; that does not validate these inputs.
Its raw trials are not automatically accessible through GitHub.

## Paired experiments and obstacle scenarios: current availability

Main supports `baseline` and `adaptive`, but legacy `baseline` has different
blocked-request limits. **Do not publish this as the matched fixed-order comparison.**
Jinda owns PR #8's logger, `fixed_order`, runner and delivery metrics; Aahana owns
PR #6's readiness-relative scenarios/sender. Once both reviewed PRs are integrated,
their existing commands are:

```bash
# Delivery-only Gazebo component pairs, NOT exploration/handover validation:
CAREHOME_ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1
CAREHOME_ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s4
# Synthetic clock/navigation policy control, NOT Gazebo evidence:
python3 -m experiments.run_pair --scenario s1
```

These commands are unavailable on current main until those PRs merge. The runner
currently grants delivery readiness itself, uses fixture destinations and does
not run autonomous exploration/manual labelling. Jinda must connect it to the
real mission and expose `fixed_order` in `mission.launch.py` before claiming
matched **end-to-end** experiments. Match both legs' request epoch, deadlines,
attempt limits, navigation profile, labels and physical obstacle timing. Aahana's
late-subscriber fallback can still anchor to an ownership heartbeat after the
original grant event is unavailable; start the sender before the grant and retain
the original epoch, or fix that contract before accepting late-start pairs.

Existing real-detector component checks on current main:

```bash
ROBOT=carehome_delivery_robot SCENARIO=clear bash simulation/verify_delivery_blockage.sh
ROBOT=carehome_delivery_robot SCENARIO=blocked bash simulation/verify_delivery_blockage.sh
ROBOT=carehome_delivery_robot bash simulation/verify_blocked_door.sh
```

The blocked-delivery oracle assumes a **permanent** Room 2 obstruction and rejects
Room 2 delivery. Do not reuse it unchanged for removal/recovery trials. Temporary
physical obstruction needs insertion after valid handover, a specified `/clock`
interval and an oracle accepting eventual Room 2 success while retry-eligible.
PR #13 supplies the S3 removal trigger. Record the verified removal and the subsequent Room 2 delivery outcome with the paired runner. The S2 people-world remains pending. For a
manual removal component probe, in the simulator's SAME `GZ_PARTITION`:

```bash
gz service -s /world/carehome/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "doorway_trolley", type: MODEL'
```

Record actual removal, scans, costmaps, detector output, results and retry/deadline
state. This manual primitive supplies neither an automated eight-second protocol
nor a passing recovery oracle. Terminally failed requests must not restart.
Do not use simulator poses/geometry as navigation input. No new blocked-route
scenario was run during publication of the startup integration.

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
`experiments/outputs/pair-<id>/`. Metrics summarises logs with a pair ID.
Run a Gazebo pair in the built Jazzy workspace with
`python3 -m experiments.ros_pair --scenario s1`. Supported scenarios are S1,
S3 (with the PR #13 removal sender), S4, S5 and S6. Each leg starts its own Gazebo and Nav2 stack with the same `--seed` (default 1).
On a VM whose headless EGL renderer fails to initialise LiDAR, use
`CAREHOME_GZ_RENDERING=display LIBGL_ALWAYS_SOFTWARE=1` with an active X display.

For S3 the Gazebo runner enables `doorway_look_first` for both legs. Override it
with `--no-doorway-look-first`. Each manifest records the robot, navigation
setting, scheduled removal and first confirmed absence of the trolley. Check
`room_2_delivered_after_removal` for the recovery outcome. A Gazebo checkout
with the pending S3 scenario refuses to start. The mock models the scheduled
removal and has no map persistence.

The runner allows 15 s after the scenario deadline to observe terminal responses.
The request deadline itself stays the same. Compare delivery phases using
`delivery_completion_seconds` (readiness to last delivery). The existing
`run_completion_seconds` includes startup. Both require all requests to be
delivered. Outside a Git checkout the revision and dirty flag are null.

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
- S2, world care_home_people: walking people (PENDING world not built yet).
- S3, world care_home_blocked: temporary blockage; the sender removes the Room 2 trolley from Gazebo 180 s after the grant, confirms it is gone with gz model --list, and retries a failed removal up to 3 times (parameters gz_world, default carehome, and trolley_model, default doorway_trolley). The sender must run with the simulator's GZ_PARTITION, or the gz call cannot reach it, and it refuses to start S3 if it missed the grant event. Record S3 with the navigation launch setting doorway_look_first:=true (off by default), e.g. ros2 launch carehome_navigation delivery_navigation.launch.py world:=care_home_blocked doorway_look_first:=true; without it SLAM keeps the old trolley cells and retries still see Room 2 as blocked. The paired runner records verified absence and the subsequent Room 2 delivery outcome.
- S4, world care_home_blocked: urgent Room 2 blocked for the whole run.
- S5, world care_home: urgent request arrives 30 s in (a control, because both controllers pick the same order).
- S6, world care_home_all_blocked: all three doorways blocked for the whole run, so nothing can be delivered. Fixed order retries the selected request up to its attempt budget. Both policies enforce the per-request deadline.

Scenarios are meant to be run through the experiment runner (experiments/ros_pair.py), which starts the world, grants readiness, applies the scenario's request_timeout_s to the task manager for both controllers, and starts the sender with simulation time. The delivery launch files also default to 900 s.

The sender only waits for delivery readiness; something else (the runner, or the mission controller) has to grant it. To run the sender by hand (for debugging):

    ros2 run carehome_task_manager request_sender --ros-args -p scenario:=s4 -p use_sim_time:=true

The sender:

- logs the scenario's world and request_timeout_s at start-up, so a mismatched launch shows in the log;
- refuses to start without simulation time (use -p require_sim_time:=false only with the wall-clock mock);
- refuses pending scenarios unless -p allow_pending:=true is set;
- warns if it starts more than 2 s after the grant;
- logs any request the task manager rejects;
- with -p exit_when_done:=true, waits up to 5 s for the task manager to reply to every request. 

Exit codes: 0 all requests sent and accepted; 1 a request was rejected or got no reply, or the S3 trolley removal failed after 3 attempts; 2 configuration error (unknown scenario, wrong clock, pending scenario, invalid file, or no grant event for S3); 3 stopped before all requests were sent or before the S3 trolley removal. Codes 1 and 3 only apply with -p exit_when_done:=true; without it the sender runs until stopped and exits 0 on Ctrl-C (2 on configuration errors).

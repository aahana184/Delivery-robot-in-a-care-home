# Integration contracts

The [Python core](../task_manager/core.py) remains independent of ROS. Source for
explicit ROS interfaces, a delivery-only Jazzy node and a mock Nav2 action server
is in [ros2_ws/src](../ros2_ws/src/). Interface generation, package builds, launch
and the matching navigation-success/delivery-status path have been verified in
our Ubuntu 24.04 arm64 Jazzy Dev Container on Apple Silicon. The new
`carehome_navigation` mission coordinates exploration and delivery through this
adapter. Runtime verification and its current startup blocker are recorded below.
Abdul's historical standalone navigation results are preserved in
[simulation setup](../simulation/README.md).

## Python API

Construct `TaskManager(navigation, path_costs, clock=clock, run_id=run_id,
policy=PolicyConfig())` for adaptive mode. Omitting `policy`, or selecting
`PolicyConfig(mode="baseline")`, retains the original non-adaptive behaviour.
`add(DeliveryRequest(...))` returns true on admission, false for exact duplicates,
and raises on invalid/conflicting input. Invalid model fields raise `ValueError`
at construction; an adapter must log those admission errors. `pending` is an
admission-order tuple; `state_of(request_id)` and `active` expose current state.
`dispatch()` maintains timers and selects/submits one request or returns `None`;
callbacks never dispatch automatically. `tick()` maintains timers without querying
paths or submitting. `attempts_of(request_id)` counts distinct submissions.
`pending` excludes `POSTPONED`; use state events to track deferred work.

`set_readiness(True, ownership_id)` applies a delivery grant; `set_readiness(False)`
pauses and requests cancellation. `cancel(request_id)` cancels pending work or
requests cancellation of the active goal. Navigation notifications use
`on_goal_response(attempt_id, accepted)`, `on_feedback(attempt_id, feedback)`,
`on_cancel_response(attempt_id, accepted)`, `on_result(attempt_id, outcome, reason)`
and `on_transport_error(attempt_id, operation, reason)`. Results accept optional
`failure=FailureReason.UNKNOWN`; detector input is `on_blockage(BlockageObservation(...))`.
Operations are `submit`, `cancel`, `result`; terminal outcomes are `SUCCEEDED`, `FAILED`, `CANCELLED`, while
rejection is a negative goal response. Notifications return false if stale or
inapplicable. `events` holds JSON-compatible dictionaries in emission order.

The ROS node uses a single-threaded executor to serialize core calls. A 0.1-second
steady-clock timer checks discovery/timeouts and dispatches eligible pending work;
policy timers use the injected run clock, including when readiness/server
availability is lost. `PathCostProvider.get_cost()` reads a cached/configured snapshot. Unresolved destinations are unavailable.

## ROS interfaces and ownership

Delivery packages: `carehome_interfaces` generates messages/services;
`carehome_task_manager` installs the adapter and the existing root Python package
without copying or modifying the core. Build from the whole repository checkout.

| Relative name | Type | Contract |
| --- | --- | --- |
| `delivery/requests` | [DeliveryRequest](../ros2_ws/src/carehome_interfaces/msg/DeliveryRequest.msg) | Input; run ID plus the four request fields below; reliable/volatile, depth 100 |
| `delivery/status` | [DeliveryStatus](../ros2_ws/src/carehome_interfaces/msg/DeliveryStatus.msg) | Run/time, request/destination/priority, state, attempt ID, reason; reliable/transient-local, depth 100 |
| `delivery/events` | [DecisionEvent](../ros2_ws/src/carehome_interfaces/msg/DecisionEvent.msg) | Structured event envelope below; details as JSON; reliable/transient-local, depth 100 |
| `delivery/set_readiness` | [SetDeliveryReadiness](../ros2_ws/src/carehome_interfaces/srv/SetDeliveryReadiness.srv) | MissionReadiness input; accepted/quiescent/reason plus current run/grant/map/time in response |
| `delivery/blockage` | [BlockageObservation](../ros2_ws/src/carehome_interfaces/msg/BlockageObservation.msg) | Detector evidence below; reliable/volatile, depth 100 |
| `delivery/ownership` | [NavigationOwnership](../ros2_ws/src/carehome_interfaces/msg/NavigationOwnership.msg) | Run/time/clock origin, grant/map IDs, ready, quiescent, reason; reliable/transient-local, depth 1 |
| `navigate_to_pose` | Standard Nav2 `NavigateToPose` | Configurable action name; mock launch uses `mock/navigate_to_pose` |

The mission controller grants only after exploration's goal has terminally finished and map/TF,
Nav2 and safety are ready. Send `ready=true`, `owner=DELIVERY`, `phase=DELIVERING`,
a fresh ownership ID and the configured map session. To revoke, send
`ready=false`, `owner=NONE` with the current run/grant/map IDs. The service may
accept revocation while returning `quiescent=false`; wait for the ownership topic
to report `ready=false, quiescent=true` before giving exploration navigation
control. Quiescence covers this delivery client only. Invalid/stale timestamps,
retired grants and mismatched IDs are rejected. The frontier controller uses the same Nav2 bridge. The delivery node cannot stop
unrelated action clients submitting goals; run only one mission launcher.

ROS timestamps are seconds relative to `NavigationOwnership.clock_origin`, a ROS
clock stamp fixed at node start; request senders must subtract that origin. Core
mocks retain their injected clocks. All simulation participants use `/clock` and
`use_sim_time`; ROS pauses pause run seconds, while transport watchdogs use steady
time. Clock faults disable dispatch and retain ownership for external
reconciliation. Graceful revocation must precede shutdown; process loss or
best-effort shutdown cancellation never proves quiescence.

`ADMISSION_REJECTED` status describes a rejected transmission, not a transition
of an existing request. Core events retain source `task_manager`; adapter events
use `task_manager_ros` with a separate sequence, including raw `nav2_result` status,
error code/message and goal-UUID mapping. Late subscribers receive bounded
history, not a complete durable log; Jinda must persist and deduplicate by
run/source/sequence. Repeated requests remain idempotent.

## Module boundaries

| Owner / module | Inputs | Outputs |
| --- | --- | --- |
| Nur: task manager | Requests, readiness, destination poses, path costs, navigation outcomes, blockage observations, injected clock | Delivery selection, one navigation attempt at a time, state/decision/staff-alert events |
| Fatima: exploration | Robot-built map, estimated pose, exploration ownership | Exploration goals, coverage/readiness information |
| Fatima: SLAM and mission controller | Sensors, odometry, TF, navigation status, room labels | SLAM map and estimated pose, exploration/delivery phases, exclusive navigation grants, destination associations |
| Nur: simulation | World/robot configuration, ROS velocity commands | Gazebo sensors, odometry, TF and simulation clock |
| Abdulmajeed: Nav2 and safety | Sensor-built map, estimated pose/TF, navigation goals and hazards | Standard Nav2 action server, recovery/motion and safety status (integration pending) |
| Aahana: sender and detector | Scenario configuration, sensor/navigation observations, run clock | Delivery requests, blockage/clear observations, repeatable scenarios |
| Jinda: logger, baseline and runner | Events, requests, seeds, policy/navigation configuration, run limits | Recorded runs, baseline behaviour and metrics defined in [experiments](../experiments/README.md) |

Exploration chooses goals; SLAM Toolbox builds the map and estimates pose; Nav2
plans and executes routes. Fatima's mission controller coordinates phases. Nur's
scheduler selects deliveries and handles outcomes. Navigation and safety own
collision avoidance and physical stopping; scheduling must not bypass them.

## Simulation boundary

`carehome_simulation` runs the custom delivery robot in Gazebo Harmonic by default
(`robot:=turtlebot3_burger` selects the packaged TurtleBot3 Burger; both expose the
interface below).
`/cmd_vel` accepts `geometry_msgs/Twist`; `/scan` publishes `sensor_msgs/LaserScan`
in `base_scan` with sensor-data QoS; `/odom` publishes `nav_msgs/Odometry` in
`odom` with child `base_footprint`. Gazebo supplies `odom -> base_footprint`;
robot_state_publisher supplies the remaining robot transforms, including
`base_footprint -> base_link -> base_scan`, from `/joint_states` and the URDF.
`/clock` drives all simulation nodes with `use_sim_time=true`. There is no
`map -> odom` transform in the simulation-only launch; the mapping launch adds
SLAM Toolbox as its sole owner.

`/simulation/ground_truth` (`tf2_msgs/TFMessage`, child `carehome_robot`) is a
world-pose diagnostic used only by the simulation smoke check. It is never
published into `/tf` or `/odom` and must not feed localisation, room labels or
controller decisions. The delivery mock uses its own wall clock and action
fixtures; it does not control this simulated robot. The integrated mission uses
only SLAM/TF and sensor/navigation observations for control. Commands are in
[simulation setup](../simulation/README.md).

## Mapping interface for Nav2

`mapping.launch.py` includes the existing simulation and starts Jazzy SLAM
Toolbox in online asynchronous mapping mode, with simulation time and no map/
pose-graph input. SLAM's parameters are `config/slam.yaml` merged with the
selected robot's `config/slam_robots/<robot>.yaml` when one exists
(`carehome_simulation.slam_params.slam_params_for`). Only `max_laser_range`
differs: 8.0 m for the custom robot and 3.5 m for the TurtleBot, each equal to
that robot's `/scan` `range_max` and to `lidar_max_range_m` in `robots.json`.
It consumes `/scan` (`LaserScan`, `base_scan`, best-effort/
volatile) and wheel odometry through TF; `/odom` (`Odometry`, reliable/volatile)
is also available to Abdul's future Nav2 stack. `/clock` is simulated time.
SLAM publishes `/map` (`nav_msgs/OccupancyGrid`, reliable/transient-local, frame
`map`, 0.05 m resolution). Unknown cells stay unknown; this is a partial sensor map.

TF owners: SLAM Toolbox `map -> odom`; Gazebo DiffDrive via `ros_gz_bridge`
`odom -> base_footprint`; `robot_state_publisher` supplies
`base_footprint -> base_link -> base_scan`, IMU/caster and wheel frames. Fixed
robot transforms are on transient-local `/tf_static`; wheel transforms are on
`/tf`. Mapping verification compares the odometry transform with wheel odometry
at its stamp and resolves the full map-to-sensor chain at scan stamps. A test-only
native observer attributes actual TF messages to publisher IDs and rejects
competing owners; multiple unused endpoints alone are not competing transforms.
Ground truth is neither a SLAM subscription nor a localisation/room-coordinate input.

Before Abdul enables Nav2, require an active SLAM lifecycle, a non-empty current
map with free/occupied cells, fresh scan/odometry, advancing `/clock`, and the
complete time-consistent TF chain with one owner per relationship. Every consumer
must use `use_sim_time=true`; do not start AMCL as another `map -> odom` source.
Resolve goals/room labels in the current sensor-built `map`, never from world
coordinates. Fatima must still establish coverage, readiness and exclusive
navigation ownership; map publication alone does not grant delivery readiness.
SLAM supplies localisation while mapping; Nav2/controller/safety configuration
and mapping-to-delivery handover are not implemented here. Restart the entire
mapping launch after a clock/world reset. Commands and bounded verification are
in [simulation setup](../simulation/README.md#sensor-based-mapping).

## Requests, identifiers and time

`DeliveryRequest` contains `request_id`, `destination_id`, `priority`, `created_at`.

| Field | Contract |
| --- | --- |
| `run_id` | Nonempty run identifier, supplied by the enclosing message; changes on reset |
| `request_id` | Nonempty string, unique within a run and never reused after completion |
| `destination_id` | Nonempty logical room label, such as `room_2`; independent of priority and coordinates |
| `priority` | Integer: 1 = low, 2 = normal, 3 = high/urgent; larger wins; reject booleans and other values |
| `created_at`, `timestamp` | Finite nonnegative seconds on the run clock |
| `attempt_id` | New unique string per navigation submission, distinct from the request ID and scoped to the run |
| `ownership_id` | New grant identifier per handover; invalidates commands/callbacks from old grants |

Reject invalid requests and future creation times without enqueueing. Exact
retransmissions are idempotent duplicates; a reused ID with different fields is a
conflict, including after completion. Log the reason in either case. Unresolved
room labels remain pending until a pose is available.

Standalone core runs use injected monotonic/deterministic seconds. ROS clock
semantics are defined above. Optional UTC metadata is for audit only.

## Readiness and navigation ownership

Readiness fields: `run_id`, `timestamp`, `phase` (`EXPLORING`, `DELIVERING`,
`STOPPED`), `ready`, `reason`, `owner` (`NONE`, `EXPLORATION`, `DELIVERY`),
`ownership_id`, `map_session_id`.

These fields describe the overall mission contract; this delivery service accepts
only DELIVERY grants and NONE revocations as specified above. Requests may queue
before readiness; their admission timeout continues while exploring.

## Destinations and path costs

Destination resolver contract: input `destination_id`, `map_session_id`; output `RESOLVED` with a
`map`-frame pose, map revision and label provenance, or `UNRESOLVED`/`INVALIDATED`
with a reason. Positions use metres, angles radians, orientations normalized
quaternions. There are no known room poses at startup and no pre-built-map/AMCL
startup workflow.

Room association: `label_destination` records operator-selected poses from RViz
`/goal_pose` in the current SLAM map, validating footprint clearance. Automatic room recognition is
not assumed. Map resets invalidate labels; major map corrections require
revalidation. Simulator ground truth must not supply localisation or silent room
coordinates; any evaluation-only ground truth stays outside controller inputs.

Proposed live path-cost query: request/destination ID, estimated start pose,
resolved goal, map revision and query time. Result: `KNOWN` with finite nonnegative cost
(proposed unit: planned path length in metres), `UNKNOWN` without a usable estimate,
or `UNAVAILABLE` when no route is found for that snapshot. Stale/mismatched
estimates become `UNKNOWN`; freshness limits require agreement.

Choose the highest eligible priority, then ascending known cost, oldest creation
time and lexicographic request ID. Within a priority, unknown costs follow known
costs and are never zero; they may be attempted if the destination is resolved.
Defer unavailable routes for reassessment. If none are eligible, wait without a
busy loop. Urgent arrivals go ahead of waiting lower-priority requests without
interrupting the active delivery. Postponement preserves priority.

## Nav2 submission, feedback and cancellation

Use [`nav2_msgs/action/NavigateToPose`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/NavigateToPose.action)
at configurable action name `navigate_to_pose`. The goal contains
`geometry_msgs/PoseStamped` and optional `behavior_tree`. Stamp the resolved `map`
pose with ROS time. Map request/attempt/ownership IDs to the ROS goal UUID locally;
these are not additional Nav2 fields.

The [navigation port](../task_manager/ports.py) exposes `submit(attempt)` and
`cancel(attempt_id)`. `NavigationAttempt` carries `run_id`, `request_id`,
`attempt_id`, `ownership_id`, `destination_id`; the adapter resolves the
logical destination to a map pose before submission. Notifications identify run and attempt,
timestamp, acceptance/rejection, feedback or terminal result. Feedback includes
estimated pose, distance remaining in metres, navigation/estimated remaining time
in seconds and recovery count. Feedback cannot establish delivery.

Normalize outcomes to `SUCCEEDED`, `FAILED`, `REJECTED`, `CANCELLED`, retaining
raw action status, error code/message and reason. Rejection is a negative goal
response; failure is an accepted goal aborted by navigation. Require matching
terminal action success and a consistent result before recording delivery.

Reserve the single active slot before submission, including pending acceptance.
Cancellation request/acceptance does not release it: wait for the matching
terminal result before a replacement. If acceptance follows a cancellation
request, cancel the accepted goal; definitive submission rejection releases the
slot. Ignore stale notifications from other attempts, grants or runs. Resolve
success/cancellation races using the actual terminal outcome. Lost results or
transport timeouts retain the reservation until reconciliation/cancellation and
raise an alert. Use futures/timers, never sleeps inside ROS callbacks.

Cancellation acknowledgements retain the slot, including negative responses;
rejection raises a staff-alert event. Repeated transport alerts are deduplicated
per attempt/operation. An observed backwards or invalid clock permanently
invalidates this manager: operational calls raise even if time catches up. The
reservation remains visible; an adapter must stop/reconcile the old goal
externally before starting a fresh manager, run ID and ownership grant.
The adapter publishes raw ROS result/status fields separately from normalized core outcomes.

## Delivery states and decisions

| Transition | Meaning |
| --- | --- |
| Admission -> `PENDING` | Valid unique request awaiting readiness/selection |
| `PENDING` -> `DISPATCHING` | Slot reserved; awaiting acceptance |
| `DISPATCHING` -> `ACTIVE` | Goal accepted |
| `DISPATCHING` -> `REJECTED` | Definitive rejection; release slot |
| `ACTIVE` -> `DELIVERED` | Matching terminal navigation success; release slot |
| `ACTIVE` -> `FAILED` / `CANCELLED` / `POSTPONED` | Matching terminal result; adaptive retry classification below; release slot |
| `DISPATCHING` / `ACTIVE` -> `CANCELLING` | Cancellation requested; retain slot |
| `CANCELLING` -> `CANCELLED` / `FAILED` / `DELIVERED` / `POSTPONED` | Actual terminal result and cancellation purpose determine outcome; release slot |
| `CANCELLING` -> `REJECTED` | Definitive rejection while cancellation pending; release slot |
| `PENDING` -> `POSTPONED` | Confirmed unavailable path; scheduled reassessment |
| `POSTPONED` -> `PENDING` | Cooldown elapsed and reassessed cost is known/unknown |
| `PENDING` / `POSTPONED` -> `FAILED` | Admission-based overall timeout |
| `PENDING` / `POSTPONED` -> `CANCELLED` | Explicitly cancelled before submission |

Terminal requests cannot be silently resurrected. Admission rejection creates an
event, not a delivery state. Transport errors remain nonterminal until reconciled.
Under the simulated-delivery convention, successful arrival counts as delivery;
physical handoff and clinical verification are outside scope. Stale or terminally
rejected, failed or cancelled attempts never count as delivered.

## Adaptive policy and baseline boundary

Delivery defaults are a 20 s blockage threshold, a 20 s retry cooldown,
three submissions per request and a 300 s standalone deadline from admission
(the mission and paired scenarios explicitly use 900 s). The
`run_started` event records the settings. Paired experiments compare
`fixed_order` with `adaptive` using the same scenario and limits. Fixed order
freezes priority and path cost at admission, skips unreachable requests and
ignores detector input. Legacy `baseline` serves a request with one submission.

Continuous valid `BLOCKED` evidence starts a grace period while the current goal
may recover. `CLEAR` or `PROGRESS` resets it; `UNKNOWN` or expiry breaks continuity
without asserting a clear path. Progress is explicit detector evidence; a missing
cost or raw feedback value is never interpreted as blockage/progress automatically.
At the threshold, request cancellation once. Acknowledgement is not terminal:
retain the reservation until the matching result. Confirmed policy cancellation
postpones the request; only then can another goal be dispatched. Rejected/lost
cancellation retains the slot and emits deduplicated transport alerts.

Postponement preserves priority and starts the cooldown at terminal confirmation.
At scheduling points after cooldown, query the cost snapshot: `UNAVAILABLE`
remains postponed for another cooldown; `KNOWN`/`UNKNOWN` returns to normal
selection. The timer can poll cheaply, but it does not requery unavailable paths
or resubmit during cooldown. All-blocked waiting emits one entry event, never
mission completion. Readiness revocation cancels active work; in adaptive mode a
confirmed cancellation leaves it postponed for a future valid grant. The cancelled
attempt still counts against the attempt budget, so on a request's last attempt it
ends `FAILED` (`attempt_budget_exhausted`) instead; fixed order does the same. Revocation
during policy cancellation retains that intent; explicit `cancel(request_id)`
suppresses further retries for every non-success result.

Count each distinct `navigation.submit` invocation once, including definitive
rejection and uncertain submission. Feedback, duplicate callbacks, cancellation,
Nav2 internal recovery and unresolved-path checks consume no attempts. Retry only
explicit `FailureReason.BLOCKED`, `NO_PATH` or `NAVIGATION_TIMEOUT` terminal
failures. `INVALID_GOAL`, `CONFIGURATION`, `UNKNOWN` and action rejection remain
terminal. `Nav2Bridge.classify_failure(status, code, message)` is an injectable
boundary. The bridge maps an aborted goal (status 6) with Jazzy planner code
208 (`NO_VALID_PATH`) to `NO_PATH`. In fixed order it also maps controller
code 104 (`PATIENCE_EXCEEDED`) to `NAVIGATION_TIMEOUT`. Ordinary adaptive treats 104 as
`UNKNOWN`; paired runs explicitly enable `enforce_adaptive_attempt_timeout`
and retry typed 104 under the same limits in both modes. The bridge retains raw status, code and message. Retries consume
the existing attempt budget, cooldown and original deadline.

After the third unsuccessful retryable attempt, emit `FAILED`, a `failure` event
and one terminal staff alert. Overall timeout is measured from admission, not
`created_at`, and also applies before readiness or while no path/server exists.
If it expires with a reserved attempt, request cancellation and alert once;
`FAILED` and ownership release wait for terminal resolution. A genuinely lost
result still needs external reconciliation. Actual matching success wins a
cancellation race, even after timeout, with `completion.details.late=true` when
applicable. No terminal request is silently resurrected.

## Blockage and logger events

Aahana's input fields are `run_id`, `attempt_id`, `ownership_id`,
`destination_id`, `observation_id`, `source`, `timestamp`, `valid_until`, `status`
(`BLOCKED`, `CLEAR`, `PROGRESS`, `UNKNOWN`). Times are run seconds relative to the
ownership clock origin. Use one fused detector stream with unique observation
IDs and strictly increasing timestamps per attempt. Evidence must not predate
submission or be future-dated; `valid_until` is exclusive and must still be in
the future on receipt. Refresh overlapping validity intervals to establish
continuous blockage. Mismatched run/grant/destination/attempt IDs, duplicates,
expired/out-of-order observations and evidence for inactive attempts are ignored.
A new attempt needs new evidence. The input is not a physical stop command.
A progress-based detector now publishes this input: `blockage_detector` in
`carehome_navigation`, source `progress_detector`, 1 s period, 3 s validity.
Its rules and Gazebo results are in
[simulation setup](../simulation/README.md#live-blockage-detection).
Detector thresholds remain Aahana's work; navigation failure alone cannot
identify an obstacle as a person or trolley.

JSON-compatible event envelope: `schema_version` (1), `run_id`, `source`,
`sequence` (increasing per source/run), `timestamp`, `event_type`, applicable
`request_id`/`attempt_id`, and `details`. Sequence disambiguates equal timestamps;
timestamps alone do not impose total ordering across nodes.

Contract event types: request accepted/duplicate/rejected, state changed, decision, goal
submitted/accepted/rejected, navigation feedback/result, cancellation
requested/response/confirmed, ownership changed, blockage observed, staff alert,
run started/finished (run-finished requires its owning module). Adaptive outputs
also include `blockage_detected`, `blockage_cleared`, `blockage_unknown`,
`blockage_expired`, `waiting_started`, `request_postponed` (reason, priority,
`next_eligible_at`), `reassessment` (cost status), `completion` and `failure`.
`goal_submitted` includes the request-local `attempt_number`; selection events
include destination, priority, cost status/value and ordering reason. Final
staff alerts deduplicate per request; transport alerts deduplicate per
attempt/reason/operation.
State details include old/new states and reason; decision
details include policy/configuration and supporting costs/observations. Staff
alerts include reason, relevant IDs, severity and suggested staff action; repeated
evidence must not produce an unbounded stream. Alerts are events for a future
consumer, not an implemented notification service.

Jinda records run manifests and unfinished states as defined in
[experiments](../experiments/README.md). An absolute `CAREHOME_LOG_DIR` enables persistence for core and ROS events.
Production namespaces and staff notification transport remain integration work.

The paired runner (`experiments/ros_pair.py`) and the mock runner accept nine
scenarios, one JSON file each in
`ros2_ws/src/carehome_task_manager/config/scenarios/`: `s1`, `s2`, `s3`,
`s3_60`, `s3_300`, `s4`, `s5`, `s6` and `s7`. `s3_60` and `s3_300` are S3 with
the trolley removed after 60 s and 300 s instead of 180 s; `s7` puts an urgent
request behind a blocked lower-priority room. Gazebo run manifests now also
have these fields:

| Field | Meaning |
| --- | --- |
| `launch_args` | Extra launch arguments given with `--launch-arg`, as an object of name to value; `{}` when none. Both runs of a pair must have the same. Metrics turns them into the `variant` column. |
| `arrivals` | For each request first reported `DELIVERED`: `room`, run-clock time `at`, ground-truth world position `x`, `y`, the room goal in the world frame `goal_x`, `goal_y`, their distance `error_m`, and `inside_room` (true, false, or null when the room has no bounds). A request without an entry was not checked. |
| `arrival_map_origin_world` | Where the SLAM `map` frame sits in the simulator world (`x`, `y`, `yaw`), measured once before the readiness grant. The map-frame room goals are converted to world coordinates with it. Missing when it could not be measured. |
| `arrivals_error` | The first problem in the arrival check, as text; present only when there was one. The check never ends a run. |

The arrival check reads simulator ground truth for evaluation only; it is never
a controller input. Field details are in
[experiments](../experiments/README.md#arrival-check).

## Configuration and shared Jazzy checks

`delivery.launch.py` defaults to no configured rooms, no readiness grant and the
standard `navigate_to_pose` action. Parameters: `destinations_file`,
`navigation_action`, `use_sim_time`, `policy_mode` (`baseline` default, `fixed_order` or `adaptive`),
`blockage_threshold_s`, `retry_cooldown_s`, `max_attempts`, `attempt_timeout_s` (fixed order and paired adaptive runs),
`enforce_adaptive_attempt_timeout` (false; set true so adaptive gets the same attempt limit and code-104 retry
as fixed order), `request_timeout_s`, `response_timeout_s` (30) and `result_timeout_s` (300, because a clear
Room 3 trip takes about 135 s); the executable also accepts `run_id`
(default: unique per startup) and `allow_test_fixtures` (false), and its own defaults are
`response_timeout_s` 30 and `result_timeout_s` 120. `mission.launch.py` also accepts
`enforce_adaptive_attempt_timeout` and `attempt_timeout_s`. Transport timeouts alert and retain the goal; they never
start a replacement. Destination files are JSON with `map_session_id`, `frame_id`,
`provenance`, `test_fixture`, and `destinations` mapping labels to `x`, `y`, `yaw`.
Real poses must be labelled in the current robot-built map, not simulator ground
truth. Real path costs are currently unknown; only test fixtures accept static
`path_cost`. Live planner costs and updating room associations remain handoffs.

[Mock coordinates](../ros2_ws/src/carehome_task_manager/config/mock_destinations.json)
are arbitrary transport-test fixtures. `mock_delivery.launch.py` opts into them
and starts the mock action server; it does not start Gazebo, SLAM or Nav2 servers.

Verified from the repository root with Python 3.9.6 and 3.12.3 (no ROS required):

```sh
python3 -m unittest discover -v
python3 -m task_manager.demo
```

For VS Code, use [the Dev Container configuration](../.devcontainer/devcontainer.json)
and run `bash .devcontainer/setup.sh`, then `bash .devcontainer/verify.sh` at the
repository root inside the container. The official Jazzy/Noble base is pinned to
a multi-architecture digest; Docker selects native arm64 on Apple Silicon.
Dependencies come from the package manifests. `ROS_DOMAIN_ID=74` and local-only
DDS discovery apply to both launch and smoke processes in this same container;
there is no host-network or simulator GUI requirement. No colcon tests are registered
yet: `colcon test-result` reports zero tests; the Python suite and ROS smoke run
separately. The verification script retains logs and stops its mock process group.

For manual testing in an existing Ubuntu/Jazzy environment, from the repository
root with rosdep/colcon installed and rosdep configured:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro jazzy -y
cd ros2_ws
colcon build --symlink-install --packages-up-to carehome_task_manager
source install/setup.bash
colcon test --packages-select carehome_interfaces carehome_task_manager
colcon test-result --verbose
export ROS_DOMAIN_ID=74
ros2 launch carehome_task_manager mock_delivery.launch.py
```

In a second Bash terminal from the repository root, use the same isolated domain:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 run carehome_task_manager mock_smoke_test
```

The smoke executable requests ownership, publishes an explicit delivery request,
and requires both a successful raw Nav2 result and matching `DELIVERED` status
before exiting zero. It has a 20-second wall-time limit and tests mock arrival
only. This build/launch/smoke path passed in the arm64 Dev Container. Stop the
manual launch with Ctrl-C when finished. The mock launch explicitly sets
`use_sim_time=false` and enables its test-coordinate fixture; real destinations
remain disabled by default.

For deterministic adaptive scenarios A/B/C (no ROS):

```sh
python3 -m task_manager.adaptive_demo
```

Add `--events` for the structured traces. For the adaptive ROS check, inside the
built/sourced Dev Container from the repository root:

```bash
bash .devcontainer/verify_adaptive.sh
```

This starts/stops its own mock launch on isolated domain 82, refusing an occupied
domain (`CAREHOME_ADAPTIVE_TEST_DOMAIN_ID` overrides it). The dedicated action is
`mock_adaptive/navigate_to_pose`; never run a mock alongside real Nav2 on one
action name. `adaptive_mock_delivery.launch.py` deliberately uses 0.4 s grace,
0.3 s cooldown, 30 s request timeout and explicit mock coordinates. The client
waits for blocked feedback, sends correlated detector evidence, requires the
original goal's matching terminal cancellation and `POSTPONED` status before
replacement dispatch, and verifies Room 1, Room 2, Room 3 successes by attempt ID.
This tests ROS transport and policy only; no Gazebo motion or real Nav2 path is
verified. Production `delivery.launch.py policy_mode:=adaptive` uses the development
defaults and requires Fatima's real readiness/map grant and Aahana's detector input.

## Autonomous exploration and handover

`mission.launch.py` starts exactly one fresh SLAM instance, Abdul's navigation
stack, the existing task manager, live progress detector and `carehome_mission`.
It loads no map or saved pose graph. SLAM remains active during delivery and
alone owns `map -> odom`; the mission additionally detects multiple observed TF
publisher IDs through the existing read-only C++ TF observer. Jazzy Python TF
metadata lacks publisher IDs, so `mission/tf_ownership` carries the observer's
reliable/transient-local JSON (`parent`, `child`, transport `gid`). Observer exit
shuts down the mission launch; cached identities cannot silently authorize an
unmonitored mission. In this launch NavFn `GridBased.allow_unknown=false`; Abdul's
standalone navigation defaults remain unchanged. No mission controller subscribes
to simulator ground truth or reads world geometry.

Coarse loop-closure uncertainty is limited by
`loop_match_maximum_variance_coarse=0.4`. The pinned setter squares that value,
giving a 0.16 m² covariance limit (Karto's native default), rather than the
wrapper's permissive 9 m² default. A recorded sensor/odometry regression
reproduces an accepted 2.4 m correction under the old setting; the stricter gate
rejects that ambiguous constraint and retains a well-constrained closure. Loop
closure remains enabled. This replay is mapper evidence, not live navigation or
completion evidence; no saved map or simulator pose enters the mapper.

Coarse loop matching also uses `loop_search_space_dimension=2.0`, searching
approximately +/-1 m around the current sensor estimate. The generic 8 m
window admitted confidently wrong matches between repeated room observations
despite the covariance gate. A second recorded-input regression reproduces that
failure with only the broad window restored and requires a useful closure to
remain with the bundled configuration. This is not a hard bound on pose-graph
corrections; drift beyond the search window may remain unreconciled. It changes
neither exploration completion nor delivery readiness criteria.

Both costmaps accept positive-infinite laser no-returns for clearing; NaN and
negative infinity provide no clearing evidence. The global `LiveObstacleLayer`
extends Nav2's obstacle layer because maximum fusion retains removed objects in
SLAM history, while stock overwrite retains free cells indefinitely. It permits
only current raytraced free cells to overwrite history, then drops those free
cells and schedules static-cost restoration on the next update. Marked obstacles
remain until observed clear. It requires a single zero-persistence `/scan` source,
unknown tracking and disabled global footprint clearing. Global clearing ends at
2.4 m, inside the unchanged 2.5 m marking range, protecting farther finite wall
endpoints. Clearing clouds must be at most 0.5 s old; rejected future stamps do
not become valid later from the latest-only buffer. Restoration happens on the
next costmap update (global 1 Hz), not at a hard half-second wall deadline.
Local footprint handling, collision monitoring, robot geometry and policy limits
are unchanged. Native layer tests use synthetic scans; real scenario evidence is
listed separately in the simulation instructions.

Managed mission/delivery launches set `allow_topic_goals=false`: only
`bt_navigator` remaps its built-in `goal_pose` subscriber to the unused
`navigation/unmanaged_goal_pose`. RViz and the room-label tool still use
`/goal_pose`. This prevents Nav2's self-action client from turning a manual label
into a competing navigation goal. The standalone navigation launch retains its
original topic-goal input by default. External action clients remain prohibited
while a manager owns navigation; topic isolation is routing, not ROS security.

Frontiers are free occupancy cells (0–20) touching unknown space, including map
edges. Four-connected search through footprint-eroded known free cells establishes
grid reachability in both SLAM and the current global master. Targets stay in known free space with 0.22 m clearance
(Burger radius 0.11 m plus margin), face the frontier, and are executed through
`Nav2Bridge` using the existing core's reservation/cancellation/result contract.
Grid origin translation/yaw and SLAM resizing are supported. Reachability in the
grid does not guarantee Nav2 success.

Cell-centred reachability uses the same circle-to-cell rectangle geometry as
arbitrary-pose clearance. The former half-diagonal approximation rejected a
0.45 m known-free opening despite its valid 0.22 m disk. Unknown and occupied
cells still block the disk; stopping-tolerance padding remains mandatory.

Selection obtains a fresh complete `GetCostmap` response asynchronously for each
survey. No new goal is submitted while waiting; missing/invalid snapshots fail
after 5 steady seconds and existing run/cancellation budgets continue. Both grids
use the execution guard's cost semantics and actual world-space disk geometry.
Equal-resolution grids use exact fractional-offset erosion; other orientations
or resolutions use direct disk checks. Each frontier cluster retains up to three
safe stand-offs, preferring spatially distinct alternatives. This is grid
feasibility, not validation of a returned Nav2 path.

Each 5 cm world-space pose key gets at most three submissions; 0.5 m bin counts
provide service fairness and do not exclude different stand-offs. Candidate
selection and native preflight share the order `(region attempts, path length,
x, y)`: changed local evidence cannot keep a repeatedly visited nearby region
ahead of every unvisited region. This is bounded service priority, not a promise
of information gain or reachability; negative path certificates still defer
unchanged connections and all independent execution checks remain mandatory.
A permanent total work cap is `max_attempts * ceil(timeout_s / retry_s)`:
240 submissions with the current 3 / 1200 s / 15 s exploration settings. Map,
pose and evidence changes never renew either counter. Exhaustion with residuals
is PARTIAL, not proof of unreachable space. The 1200 s deadline is unchanged.
In dual-grid mode the 15 s cooldown applies to the same pose; a distinct alternative may start
after the previous raw terminal result. Local SLAM/master feasibility fingerprints
defer unchanged attempted poses, including success without new information.
Timestamps, remote map growth and rolling-window shifts alone do not reset them.
Changed nearby evidence permits reconsideration within the same attempt cap.
An explicitly correlated rejection before the first planning admission may also
reconsider that endpoint after changed start evidence. Start fingerprints are
cell-centre anchored so jitter within the same cell does not renew them. Crossing
a cell boundary can change context, but never resets either attempt counter. Endpoint or
post-admission failures do not establish a failed initial connection for other goals.
Retry fingerprints cover the endpoint and local stand-off region, not a remote
route: a distant route change alone may leave an attempted pose deferred. Global
connectivity is recomputed, but this conservative limit can still yield PARTIAL.
If all approaches are blocked/deferred, selection reassesses for at most 15 s,
then reports PARTIAL with raw frontiers retained. Per-goal timeout is 90 simulation seconds; overall
exploration timeout is 1200. Even success with no new map information consumes
the budget. Candidate endpoints reserve the configured Nav2 XY stopping tolerance
in addition to the 0.22 m clearance disk; actual-pose/path clearance stays 0.22 m.
Mission launch reads the tolerance from the same bundled file passed to Nav2.
Exploration supplies an explicit guarded BT in `NavigateToPose.behavior_tree`.
Before `FollowPath`, it checks the **returned endpoint** with that stopping
margin against both the live SLAM grid and a complete `GetCostmap` master
snapshot requested after the plan. It does not add NavFn's 0.30 m search
allowance to every requested goal, or disable valid shifted endpoints.
Unknown/occupied SLAM cells and unknown/lethal master cells remain unsafe;
master costs 1–253 are nonlethal/inscribed planning costs, not obstacle geometry.
Only 254 is lethal and 255 unknown in the raw master; the 0.22 m disk already
includes the robot radius. Each grid uses its own origin/resolution. Static-layer
resampling and retained scan marks can legitimately make that disk fail in the
master when it passes in SLAM; fresh response stamps do not renew sensor evidence.
Exploration route selection and each newly returned plan additionally reserve
`tracking_allowance_m` (default 0.10 m, development setting, not a guaranteed
tracking bound). The planning check uses 0.32 m with the default; its endpoint
uses `0.22 + max(tracking_allowance, XY tolerance)`, preserving the 0.42 m
stopping disk. A nominally safe start below this reserve can use a certified
start transition: both grids must certify the entire swept 0.22 m disk, and
minimum distance to occupied/unknown geometry must not decrease. A farther
cell may be approached only if a non-approached cell is proved continuously
closer using exact piecewise-quadratic comparisons; this avoids treating wall
raster cells as independent clearance minima. Full reserve
must be established within `start_transition_max_m` (default 0.5 m);
all subsequent path segments and endpoints retain
normal planning requirements. Before execution, a rejected nearest-polyline join
can be replaced by an explicit robot-to-forward-waypoint prefix. Both grids
must certify its complete swept geometry and the untouched reserved suffix;
if raw waypoints offer no certificate, the constructor also tests observed
reserve-safe SLAM cell centres inside the remaining bound, with a fully reserved
connection to the forward suffix. This is a bounded geometric search, not a
distance-only waypoint acceptance or permission to traverse unknown cells.
The original returned endpoint is preserved. The constructed `validated_path`
is consumed by both the independent execution guard and `FollowPath`.
A bounded native memo retains only exact rejected robot-to-waypoint transition
tests on unchanged complete grids. It still tests other joins and certifies each
suffix independently; no positive admission is reused by this memo. This avoids
repeating a known native connector test, not all NavigateToPose planning requests
for unseen endpoints. Changed geometry invalidates the memo without renewing work.

`exploration_path_check` owns the transition odometry episode across replans,
cancellations and replacement navigation goals. `/mission/check_exploration_path`
(`CheckExplorationPath`) returns the authoritative remaining allowance; an empty
path is a selection hint only. With a returned planner path, it certifies the
complete connector and suffix on current SLAM/master grids before navigation
submission. The authority rejects requests differing from its fixed clearance,
reserve, stopping tolerance or distance configuration. Invalid/discontinuous
odometry and an authority restart cannot renew an active allowance.
Selection uses this remaining distance; only a fresh native path certificate can
reach dispatch. Negative preflight results are retained for unchanged grid/start
and candidate evidence, with a permanent work cap derived from the existing
exploration work limit. They consume no navigation attempt. Policy cooldowns use
elapsed mission time; sensor/certificate freshness uses ROS time. Execution
admission independently rechecks current authority state and geometry.
Native freshness failures use `EVIDENCE_UNAVAILABLE:`; ledger discontinuities or
exhaustion use `LEDGER_INVALID:`. A transient failure invalidates cached hints
and holds selection with no navigation submission for at most **5 steady
seconds**. Reassessment is rate limited to 10 Hz. A pending complete path is
rechecked against fresh native inputs without replanning or charging another
attempt; a fresh hint alone cannot restart that bound. No ledger distance,
episode, retry or mission budget is renewed. Epoch changes and actual episode
odometry discontinuities remain hard failures. During execution the existing
planning/clearance guards still halt an invalid goal; its matching terminal
result is required before the manager can reassess and dispatch another.
Execution preserves a same-epoch `EVIDENCE_UNAVAILABLE:` reason. After a matching
FAILED terminal, that diagnostic does not blacklist unchanged endpoint geometry;
the existing cooldown, pose/work budgets and fresh native preflight still apply.
Geometry failures, cancellation and authority restarts retain their deferrals.

Candidate-check timeout is separate from authority loss. The existing five-second
client bound never permits an unfinished/expired certificate to dispatch. Native
connector search cooperatively observes the same five-second work deadline and
returns `CANDIDATE_TIMEOUT:` without accepting a path. Its unchanged suffix is
checked once to prune impossible joins; every surviving complete connector and
suffix still receives the original independent clearance/stopping validation.

On a client timeout, the selector defers that candidate in its unchanged evidence
context and retains the sole outstanding future for settlement. A late response
is discarded, including a positive result. A late accepted planner goal is
cancelled and its terminal result awaited; cancel acknowledgement is insufficient.
No further work is enqueued during settlement. Failure to settle within another
five steady seconds ends assessment with a specific reason; this does not extend
the certificate/authorization deadline. Successful settlement requires fresh
same-epoch authority before alternatives. Completed geometric negatives can defer
an old candidate even when their stamp has aged; they never authorize motion.
Native/OS scheduling is not a hard real-time guarantee, so the client fence is
still required. State-only query timeouts likewise retain one future, not a queue
of replacements. Geometry retries do not renew navigation or transition budgets.

Every native return now records its stage, ROS clock type/use_sim_time, snapshot
stamps, receipt ages, unchanged configured freshness limits and ledger before/
after state on `/mission/transition_state`. `/mission/preflight_map` captures the
SLAM grid on rejected native evidence; `/mission/preflight_costmap` captures the
queried master even on rejection. TF receipt fields refer to a diagnostic `/tf`
subscriber, not an internal TF-buffer insertion timestamp. Missing inputs have
receipt age -1. Live grid/TF validity is independent of ledger integrity.

SLAM publishes TF at 50 Hz but, without restamping, its timestamp is the last
scan stamp + 0.2 s. New scan evidence is normally 5 Hz; the latest common robot
TF also depends on odometry. The unchanged 0.2 s native limit is satisfiable at
normal cadence but cannot be guaranteed through producer/transport delays.
Repeating an old TF publication does not refresh its evidence. Waiting must not
restamp evidence, extend the age limit or clear obstacles.

`/mission/transition_state`, `/mission/preflight_costmap` and
`/mission/preflight_path` record the authority decision and checked geometry.
An already admitted constructed path stays stable during tracking in the same
odometry episode. Its original monotone-prefix/reserved-suffix certificate is
rechecked on current grids, and the complete actual robot-to-polyline connection
retains the independent 0.22 m swept check plus the transition stopping protection
described below. Deviation is capped by the existing 0.10 m planning
allowance; deviation plus remaining path distance to reserve must fit the
remaining 0.5 m budget. Nondecreasing clearance is a conservative admission
assumption, not a proven collision-safety requirement for an imaginary shortest
tracking reconnect. Full reserve ends this tracking privilege; a new episode
requires fresh admission. Odometry may wait at most one 20 ms sample for the
selected TF timestamp, preserving existing freshness/discontinuity checks.
Selection seeds the reserve-eroded graph only
through such safe straight connections; returned NavFn paths are independently
checked. Actual odometry distance is accumulated continuously across replans and
BT halts, with a shared episode budget until full reserve is observed. Missing,
discontinuous or pose-unaligned distance evidence fails closed. This is
admission filtering, not NavFn rerouting. It may reject
nominally feasible paths/replans without the reserve. Readiness still assesses
its existing nominal routes and does not discard blocked residual information.
The exact swept remaining execution path and current disk retain 0.22 m clearance.
Robot-dependent checks rerun on BT ticks; complete master snapshots refresh
after 200 ms between completed queries, with a bounded 100 ms service wait.
Invalid frames, stale grids/TF, snapshot failures or lost clearance abort the
exploration goal and halt its follower. The existing owner handles bounded
reassessment; no generic recovery motion bypasses that check. Delivery keeps
Abdul's default recovery BT and unchanged shared planner/controller settings
in both baseline and adaptive modes. All slots still wait for raw terminal results.

A geometric start-transition certificate does not certify RPP's lookahead arc
or braking. On its first successful admission, an exploration goal below the
planning reserve selects the named `Transition` controller; that choice remains
latched across its replans. Full-reserve goals and delivery retain `FollowPath`.
If a full-reserve exploration goal later needs a low-reserve connection, its
planning gate fails closed; the owner must await the terminal result before a
new goal can select `Transition`. Updating a path never silently swaps an active
controller or renews the shared distance allowance.
`Transition` uses real RPP with 0.25 m lookahead (greater than the 0.20 m goal
tolerance), 0.05 m/s speed and heading alignment. These settings alone grant no
motion: after a stationary hold, fresh odometry, safety-chain output, TF, SLAM,
master and authority state must certify each generated command. The entire
one-second command-lease arc is checked with a disk enlarged by
`speed_bound * 1s`, reserving direction-independent stopping displacement.
The speed bound includes configured and observed speeds; at 0.05 m/s the initial
disk is 0.27 m, while the independent execution requirement remains 0.22 m.
The same stopping distance is reserved from the authoritative remaining
transition allowance, without resetting it. Until the authority confirms actual
full reserve, the entire command lease plus stopping displacement must fit that
allowance; a predicted future crossing never releases it. Unknown cells remain unsafe.
An insufficient stopping envelope rejects the controller command before motion;
the existing bounded controller failure and terminal-result handling apply.
This development envelope assumes the existing 1 s smoother command timeout
and independently verified stopping within 1 s; it is not a general latency,
mapping-error or physical safety guarantee. The original nominal-path,
endpoint, independent execution, ownership and readiness checks remain intact.
`/transition_controller/events` records proposals/rejections, stopping allowance,
lease, authority episode/distance, velocities and grid/TF timestamps;
`/transition_controller/costmap` records changed master snapshots.

The shared stopping contract is implemented in `transition_admission.hpp`.
`CheckExplorationPath.valid` describes ledger/observation validity;
`accepted` on an empty query also gates current start eligibility, and
`stopping_allowance` carries the authoritative extra displacement in metres.
Its bound includes the current output and one command lease of recent odometry,
so a stopped robot can be reconsidered after genuine motion evidence changes.
Selection consumes that hint before planning; native preflight protects the
complete connector with `0.22 + stopping_allowance`, retains the 0.32 m normal
route/0.42 m endpoint requirements, and reserves stopping distance from the same
remaining ledger. The BT and controller recheck the same contract; the controller
never silently substitutes a different path. Negative caches include allowance.
Rebuild both `carehome_interfaces` and `carehome_navigation`; retained legacy
binaries require their matching historical service definition.

A blocked start yields no candidates or navigation attempts. Reassessment is
bounded by the existing 15 s retry window (5 s if the execution disk is unsafe),
without renewal on timestamps/revisions or a cached positive hint contradicted
by newer local grid evidence. Persistent rejection ends as `FAILED`
with a specific `BLOCKED_START` reason and residual frontiers preserved. Changed
accepted evidence can resume selection without resetting work/distance budgets.
Readiness remains false while start admission is blocked; existing readiness
criteria, terminal-result ownership and the independent 0.22 m guard are intact.
The four recorded admission regressions are now ordinary passing tests.

This fixes futile submissions, not recovery from an already inadmissible pose.
The historical preceding goal ended below 0.27 m while still above 0.22 m;
map/TF changes also affect that margin. No terminal-clearance invariant or
recovery from such a pose has been demonstrated. Admissible live component
motion and bounded live rejection are separate from a full mission/handover.

`exploration_goal_pose` mission events record requested poses, request/attempt
IDs and selection-map revision/stamp. `/mission/path_validation` is JSON
`std_msgs/String` with guard-instance sequence, requested/returned coordinates,
ROS simulation stamps, both grid hashes and verdict/reason.
Planning uses `ExplorationPlanClear`; execution retains the unchanged
`ExplorationPathClear`. Planning audits add `role: "planning"`, transition
length/travel/limit and odometry stamp. Constructed paths are recorded on
`/mission/validated_path`; `path_stamp` identifies the path actually passed to
the guard/controller, while `raw_path_stamp` identifies NavFn's `/plan` input.
Connector join/original-rejection/cache fields and tracking deviation expose
construction and stable tracking. Record both path topics for new runs.
`initial_admission` means before the first successful planning admission for the
stamped goal; `negative_connector_cache_hits` counts exact native negative reuse.
`frontier_choice` additionally reports attempted poses, total attempts and work
limit. Initial endpoint deferral requires an explicit native rejection, matching
goal stamp/position and initial phase; malformed or stale audits cannot defer it.
Distinguish records by role/clearance
(0.32 versus 0.22 by default) and stamps, not sequence numbers alone.
`/mission/path_validation_costmap` records the complete master data when its
geometry/cells change; `costmap_data_stamp` links a verdict to that snapshot.
GetCostmap stamps describe snapshot-response time, not sensor acquisition time.
`frontier_survey` events record candidate poses/fingerprints, filtering reasons,
input stamps and processing time; each candidate's `narrow` and `look_in` flags
show the corridor-first classification. `/mission/selection_costmap` records each
complete selection input; `exploration_goal_pose.selection_costmap_stamp` links
the dispatched pose to it. `frontier_choice` records waiting/exhaustion reasons.
Selection never clears historical occupied cells because of observation age.
These diagnostics complement `/map`, `/scan`, `/tf`, `/odom`, `/plan` and action
records; `DecisionEvent` timestamps retain their existing run-relative convention.

`COMPLETE` requires no remaining free/unknown boundary for at least
5 s across fresh map messages, with a valid robot footprint. Residual unreachable
or exhausted frontiers yield `PARTIAL`; an unsafe footprint that cannot reconcile
within 5 s yields `FAILED`; budget expiry yields `TIMEOUT`. After terminal navigation,
a map/TF mismatch holds stationary without a new goal. A subsequent map revision
and the unchanged clearance check are required to resume; new unsafe maps cannot
extend the 5 s window. Completion settling restarts after reconciliation. These outcomes never mean full environment coverage.
`READY_FOR_DELIVERY_WITH_RESIDUALS` permits operational handover; `COMPLETE`
remains the independent frontier-exhaustion outcome. `PARTIAL`, `TIMEOUT` and
`FAILED` still stop after terminal reconciliation. This is the team's project
design revision of 30 November 2026, not a claim of explicit lecturer approval.

The fresh mission launcher uses autonomous live SLAM with no saved map/state.
Readiness requires all three observed destinations manually associated in the
current map session, current known-free routes through both SLAM and master,
valid 0.42 m stopping disks and a currently safe robot footprint. Current sensor,
clock, lifecycle and exact-scan localisation coherence checks remain mandatory.
Global mapping plateau, exhaustive unknown-information bounds, a 60 s cumulative
correction/grid-phase window and successful-stop counts are not delivery barriers.
Useful unexplored space may remain. No unknown cell becomes traversable.

Fresh SLAM uses a bounded three-scan stationary evidence batch before the normal
0.1 m / 0.1 rad admission gates resume. `startup_scan_count` is bounded to 1–5
(upstream-compatible default 1; project config 3). The wrapper alone enforces
scan cadence, pause/throttle and startup stabilisation; Karto's duplicate time/
motion admission is disabled after that filter. Matching, occupancy confidence,
unknown cells and all navigation certificates remain unchanged. This collects
actual observations and does not authorise motion or delivery by itself.

Frontier selection retains cell-centred goals. Only when none pass the grid checks,
it examines at most 32 reachable cells with 24 subcell offsets each. Exact
SLAM/master endpoint disks, a swept connection to the reachable cell centre and
normal NavFn/native preflight remain mandatory. Surveys report `slam_endpoint`
rejections and subcell work counts. A refined goal already within XY tolerance
needs a heading change larger than the configured yaw tolerance plus SLAM's
minimum travel heading. Successful sensing cannot repeat under unchanged local
map evidence; existing pose/work budgets and cooldowns remain authoritative.

Corridor first (only for robots with `exploration_corridor_first` true in
`robots.json`, passed to the mission node as `corridor_first`; today the custom
robot). `wide` is the 4-connected part of the reachable stopping-disc
cells (clearance plus stop tolerance, clear in both grids) joined to the ones
nearest the robot. A target outside it is `narrow`: reaching it needs a gap
narrower than the stopping disc. Only when some target is narrow, each frontier
cluster without a wide target gets a `look_in` goal at the wide cell nearest to
it through known free space (within 6 m), facing it; at most six per survey,
0.5 m apart, serving the most frontier cells, never on a target or within the
stop tolerance of the robot. While a wide goal is still open (`holding`),
`ranked_goals` orders by (`narrow`, region attempts, path length, x, y);
otherwise by (region attempts, path length, x, y), as without corridor first.
When preflight finds nothing to try because narrow goals are held for a wide
goal that is cooling down, it returns the survey with `held` set, and `choose()`
answers WAIT without starting its PARTIAL window.
`admissible()`, used by `choose()` and candidate preflight,
drops narrow goals while a wide goal is still open (its pose and its 0.5 m region
below `max_attempts`, not deferred with unchanged evidence, not sensed, and for
preflight not rejected in the current context); a cooldown does not release it.
The stopping disc includes `tracking_allowance` when that is larger than the
stop tolerance, as for every frontier goal. This changes only which
candidates are proposed and their order: every stand-off, preflight and
execution check is unchanged.

Committed SLAM `/pose` (`map`, `base_footprint`) is paired with exact scan-time
`odom -> base_footprint`; the live map-to-odom transform must agree numerically.
Motion-compensated innovations remain diagnostics, not an absolute-accuracy
certificate or a long-window handover veto. A current inconsistency withholds
validation. Readiness is revalidated against current routes until grant, with
existing in-flight grant reconciliation and safe revocation retained.

All committed scan-time updates remain paired, including reversals between manager ticks.
Exact-time TF is retried for at most 5 s, with a 100-pose queue bound. Missing,
stale, malformed or unpaired evidence cannot authorize readiness. Live SLAM TF
must numerically agree with the committed pair; its publisher may briefly use a
new scan timestamp with its previous matrix. This callback-order mismatch holds
certification without inventing a pose jump. An unchanged committed correction
can be held while stationary only with coherent live TF and the existing fresh
scan/map/odom and lifecycle checks. `localisation_consistency` records committed
scan stamps and innovations; assessments record coherence and current evidence age.

The full certificate is rechecked against current maps/routes/localisation until
grant submission. An invalid unsent grant is withdrawn; an in-flight grant is
reconciled before revocation/release. Cancellation acknowledgement still cannot
release a navigation reservation. Unknown cells remain unchanged and are reported
in `residual_readiness_assessment` / `exploration_finished` evidence, with policy
`observed_destinations_v1`, unknown area and frontier count. Readiness
does not assert complete environmental coverage or validate a semantic room label.

`mission/state` is a reliable/transient-local `std_msgs/String` JSON heartbeat
with run/session IDs, phase, exploration outcome, health/configuration reason,
mission clock origin and observed navigation quiescence. While exploring it also
shows `last_readiness_rejection`, the latest reason the readiness check rejected
handover (for example a label too close to a wall); it never changes a decision.
It stays after exploration stops without handover (TIMEOUT, PARTIAL, FAILED), as
the reason handover never came, and is empty after exploration COMPLETE, when
`destinations` explains any wait. `mission/events` uses
`DecisionEvent`, source `mission`, its own sequence and seconds relative to that
mission origin. Delivery event sources and the delivery clock origin are unchanged.
Exploration core events are prefixed `exploration_` so exploration arrivals never
count as delivery completions.

The controller waits for delivery revocation/quiescence before exploring, then
waits for exploration's matching terminal result before `GRANTING`. Readiness
requires fresh `/map`, `/scan`, `/odom`, map/robot TF, advancing ROS time, active
SLAM and six Nav2/safety lifecycle nodes, the real action server, and all required
room labels with clearance in this run's `map` frame/session. Labels from another
session or test fixtures are rejected. `delivery/reload_destinations` (`Trigger`)
works only while revoked/quiescent and reports JSON `sha256`/`map_session_id` of
the exact loaded file. The mission compares that hash before granting ownership.
The detector watches the same file; before labels are available it uses route
distance only.

The mission renews DELIVERY readiness every steady second; this launch sets
`readiness_lease_s=3` (legacy launch default 0 disables leases). Lease expiry,
health loss, invalidated labels or `mission/stop` (`Trigger`) revoke readiness
and cancel active work. Acknowledgements/timeouts never establish quiescence.
Lost action results, uncertain initial readiness grants and clock faults require
external reconciliation and never authorize another navigation owner. STOPPED
is published only after observed terminal quiescence. Prefer the stop service
and wait for STOPPED before Ctrl-C; forced process loss cannot prove release.

## Integration evidence — 24 November 2026

Fetch confirmed `origin/abdulmajeed` and `origin/main` have identical content;
`origin/main` c968a1f contains Abdul's actual navigation, safety, detector and
check scripts. `nur` e26b5cf is its ancestor. That snapshot is applied as unstaged
working files on `nur`; branch pointers/index are unchanged and final Git history
integration remains the user's task. No merge commit is required by this ancestry.

Before runtime fixes, host Python 3.9.6 and 3.13.18 ran 199 tests:
196 passed, 3 existing opt-in desktop/ROS runtime tests skipped. PyYAML was
installed only under `/tmp/carehome-testdeps` for the YAML checks. Compilation,
package XML/shell syntax checks and both existing mock demos also passed.
Host Python checks cover synthetic occupancy grids, exact footprint clearance,
rotated origins, unreachable frontiers, retries, timeouts, terminal-result
handover, lease loss, room labels and loaded-file fingerprints. Detector-to-policy
checks use the real detector algorithm with explicitly synthetic feedback and
controlled action futures for persistent and temporary obstruction. Existing
baseline/adaptive demos remain mock checks. No test result here establishes
physical navigation or actual obstacle clearance.

The initial sandboxed runtime diagnosis was incorrect: the Docker executable
exists. Starting `/Applications/Docker.app` outside the sandbox restored the
existing engine and stopped Dev Container; no application reinstall, reset,
Docker data deletion or volume deletion was needed. The old container lacked
Nav2; installing the manifest rosdeps restored it and all four packages built.
Colcon reports zero registered tests across all four packages; Python/native ROS
checks run separately. The initial runtime-recovery Jazzy/Python 3.12.3 suite ran 205 tests
with `RUN_DESKTOP_INTEGRATION=1 RUN_MAPPING_INTEGRATION=1`: all passed, none
skipped. Earlier default runs skipped the two desktop tests and one mapping
interruption test; these were subsequently enabled and run. Both existing ROS
mock smoke checks passed and remain labelled transport/policy evidence.

Real checks now include Room 1 navigation (SUCCEEDED/error 0, inside room,
48.2 s), standalone clear deliveries to all three rooms (256.7 s, no BLOCKED
observations), and an eight-second physical trolley obstruction (126.21 s to
Room 2 success, no postponement, minimum evaluation clearance 0.246 m).
The persistent physical trolley check also passed (300.7 s): terminal
cancellation preceded both postponements, Room 1 succeeded, and Room 2 ended in
request-timeout failure with a staff alert after three submissions. Minimum
evaluation clearance was 0.212 m. These delivery checks use explicitly marked
fixture poses and do not establish mission handover. A late-removal case failed despite successful physical trolley
removal: three attempts, postponement and a terminal staff alert. Its logs remain
part of the evidence, not a passing temporary-recovery result.

Before the pinned mapper fix, three real fresh launches entered EXPLORING and immediately reported FAILED.
The first recorded map showed:
15 unknown cells intersecting the required 0.22 m startup disk (zero occupied
cells there). Every run submitted zero exploration goals, granted delivery zero times,
and remained quiescent. Final teardown completed cleanly and all test-domain
graphs were empty. No clearance threshold or unknown-space policy was
relaxed. Those runs established no positive handover or labelling evidence.
Geometry/ground truth did not supply the analysis or controller pose.

The startup follow-up fixes REP-117 positive-infinite no-return clearing in a
checksum-pinned SLAM Toolbox 2.8.5 overlay. Only those valid rays clear occupancy;
NaN/too-close sectors remain unknown and no-return points never become matching
features. Raw sensor and Nav2 safety contracts are unchanged. Surveying now waits
until the existing goal is terminal, so repeated unused floods cannot starve
clock/sensor callbacks; health checks and cancellation deadlines still run.
Freshness faults report stamp/reception ages with unchanged limits. The follow-up
suite passed 216 checks with all opt-ins enabled and none skipped. Actual mission outcomes, manual-label evidence and exact commands are maintained in
[simulation/README.md](../simulation/README.md#runtime-verification--24-november-2026).

Conservative residual-frontier handling may stop with PARTIAL around inaccessible
unknown pockets; no percentage coverage or automatic room recognition is claimed.
Labels need operator revalidation after major SLAM corrections. Path costs remain
UNKNOWN; live planner cost ranking and Jinda's experiment/evaluation work are
unchanged. Strict freshness thresholds and frontier budgets need runtime tuning.

The current mapping candidate keeps the 2 m loop-search window and strengthens
the distance prior (`distance_variance_penalty=0.1`); scan matching remains enabled.
Recorded-input error oracles use same-run alignment and simulator truth only
offline. They do not supply localisation or establish mission readiness. New
live delivery/recovery outcomes and remaining bias are recorded in
[simulation/README.md](../simulation/README.md#local-tracking-and-retry-eligible-follow-up--26-november-2026).
The earlier 45-goal run FAILED with valid manual labels and zero delivery grants.
Its terminal mapped footprint was unsafe; missing late raw evidence leaves the
cause unconfirmed. The returned-endpoint guard described above now checks the
actual path and stopping clearance before controller execution. The subsequent
fresh run ended PARTIAL after 24 successful goals, with 182 residual frontier
cells and zero delivery grants. All 72 guard rejections involved unshifted
endpoints: SLAM certified their stopping disks but the global master did not.
That earlier run manually labelled only Room 1. The subsequent dual-grid trial
ended TIMEOUT after 74 successful goals, with 92 raw frontier cells, zero labels
and zero delivery grants. Candidate filtering does not predict later grid changes:
the execution guard remains authoritative. COMPLETE/PARTIAL/FAILED/TIMEOUT,
terminal-only ownership and readiness checks remain unchanged; see outcomes in
[simulation/README.md](../simulation/README.md#returned-endpoint-clearance--26-november-2026).

The blockage detector handles SIGINT/SIGTERM by ending its callback loop before
logging counts, destroying subscriptions and shutting down the ROS context. This
changes teardown ordering only; observation timing and policy are unchanged.

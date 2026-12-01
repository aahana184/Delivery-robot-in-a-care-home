# Integration contracts

The [Python core](../task_manager/core.py) remains independent of ROS. Source for
explicit ROS interfaces, a delivery-only Jazzy node and a mock Nav2 action server
is in [ros2_ws/src](../ros2_ws/src/). Interface generation, package builds, launch
and the matching navigation-success/delivery-status path have been verified in
our Ubuntu 24.04 arm64 Jazzy Dev Container on Apple Silicon. Fatima's mission
controller, exploration and SLAM remain outside this adapter. Adaptive policy
is verified with deterministic and ROS navigation mocks only.
Real Nav2 integration remains unverified; the separate
[Gazebo setup](../simulation/README.md) provides motion, sensors and simulation time.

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

Fatima grants only after exploration's goal has terminally finished and map/TF,
Nav2 and safety are ready. Send `ready=true`, `owner=DELIVERY`, `phase=DELIVERING`,
a fresh ownership ID and the configured map session. To revoke, send
`ready=false`, `owner=NONE` with the current run/grant/map IDs. The service may
accept revocation while returning `quiescent=false`; wait for the ownership topic
to report `ready=false, quiescent=true` before giving exploration navigation
control. Quiescence covers this delivery client only. Invalid/stale timestamps,
retired grants and mismatched IDs are rejected. No exploration controller is
implemented, and this node cannot stop unrelated action clients submitting goals.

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

`carehome_simulation` uses the packaged TurtleBot3 Burger in Gazebo Harmonic.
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
fixtures; it does not control this simulated robot. Mission handover, exploration
and real Nav2 remain teammate integration work. Commands are in
[simulation setup](../simulation/README.md).

## Mapping interface for Nav2

`mapping.launch.py` includes the existing simulation and starts Jazzy SLAM
Toolbox in online asynchronous mapping mode, with simulation time and no map/
pose-graph input. It consumes `/scan` (`LaserScan`, `base_scan`, best-effort/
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
before readiness. Exploration coverage criteria remain Fatima's responsibility.

## Destinations and path costs

Proposed live resolver: input `destination_id`, `map_session_id`; output `RESOLVED` with a
`map`-frame pose, map revision and label provenance, or `UNRESOLVED`/`INVALIDATED`
with a reason. Positions use metres, angles radians, orientations normalized
quaternions. There are no known room poses at startup and no pre-built-map/AMCL
startup workflow.

Proposed room association: an operator labels entrances observed in the SLAM map.
Fatima and Nur must agree the procedure. Automatic room recognition is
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

Development defaults: `blockage_threshold_s=20`, `retry_cooldown_s=20`,
`max_attempts=3`, `request_timeout_s=300`. These are configurable, unvalidated
settings, recorded in `run_started.details.policy_config`. Both modes share the
same priority/cost/time/ID ordering and non-preemption. Baseline mode preserves
the original one-submission/terminal-outcome behaviour and ignores detector input;
it is a compatibility boundary, not Jinda's completed fixed-order/Nav2-retry
experimental controller. Matched budgets, navigation recovery and scenario rules
in [experiments](../experiments/README.md) still need to be applied before comparisons.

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
confirmed cancellation leaves it postponed for a future valid grant. Revocation
during policy cancellation retains that intent; explicit `cancel(request_id)`
suppresses further retries for every non-success result.

Count each distinct `navigation.submit` invocation once, including definitive
rejection and uncertain submission. Feedback, duplicate callbacks, cancellation,
Nav2 internal recovery and unresolved-path checks consume no attempts. Retry only
explicit `FailureReason.BLOCKED`, `NO_PATH` or `NAVIGATION_TIMEOUT` terminal
failures. `INVALID_GOAL`, `CONFIGURATION`, `UNKNOWN` and action rejection remain
terminal. `Nav2Bridge.classify_failure(status, code, message)` is an injectable
boundary; its default is `UNKNOWN`. Installed Jazzy results do not provide a
portable rich error taxonomy, so this adapter does not guess retryability from
error text. Live error classification still needs an agreed Nav2 mapping.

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

## Configuration and shared Jazzy checks

`delivery.launch.py` defaults to no configured rooms, no readiness grant and the
standard `navigate_to_pose` action. Parameters: `destinations_file`,
`navigation_action`, `use_sim_time`, `policy_mode` (`baseline` default, `fixed_order` or `adaptive`),
`blockage_threshold_s`, `retry_cooldown_s`, `max_attempts`, `attempt_timeout_s` (fixed order only), `request_timeout_s`;
the executable also accepts `run_id`
(default: unique per startup), `allow_test_fixtures` (false), `response_timeout_s`
(30) and `result_timeout_s` (120). Transport timeouts alert and retain the goal; they never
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

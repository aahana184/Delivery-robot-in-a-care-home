# Integration contracts

These are proposed contracts. The task-manager core and ROS adapters are not
implemented. Keep the Python core independent of ROS imports; adapters translate
its data and asynchronous notifications to ROS 2 Jazzy.

## Module boundaries

| Owner / module | Inputs | Outputs |
| --- | --- | --- |
| Nur: task manager | Requests, readiness, destination poses, path costs, navigation outcomes, blockage observations, injected clock | Delivery selection, one navigation attempt at a time, state/decision/staff-alert events |
| Fatima: exploration | Robot-built map, estimated pose, exploration ownership | Exploration goals, coverage/readiness information |
| Fatima: SLAM and mission controller | Sensors, odometry, TF, navigation status, room labels | SLAM map and estimated pose, exploration/delivery phases, exclusive navigation grants, destination associations |
| Abdulmajeed: simulation and safety | World/robot configuration, navigation commands, sensor hazards | Webots sensors, odometry, TF, simulation clock, enforced stopping and safety status |
| Aahana: sender and detector | Scenario configuration, sensor/navigation observations, run clock | Delivery requests, blockage/clear observations, repeatable scenarios |
| Jinda: logger, baseline and runner | Events, requests, seeds, policy/navigation configuration, run limits | Recorded runs, baseline behaviour and metrics defined in [experiments](../experiments/README.md) |

Exploration chooses goals; SLAM Toolbox builds the map and estimates pose; Nav2
plans and executes routes. Fatima's mission controller coordinates phases. Nur's
scheduler selects deliveries and handles outcomes. Navigation and safety own
collision avoidance and physical stopping; scheduling must not bypass them.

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

Use an injected deterministic clock for mocks, ROS time with `/clock` and
`use_sim_time` for simulation, or monotonic seconds relative to a shared run start
for standalone runs. Senders must use the same clock domain. Simulation pauses
pause elapsed time. A backwards jump/reset ends the run and requires a new run ID
and ownership grant; reject callbacks from the old run. Optional UTC audit metadata
must not enter duration calculations.

## Readiness and navigation ownership

Readiness fields: `run_id`, `timestamp`, `phase` (`EXPLORING`, `DELIVERING`,
`STOPPED`), `ready`, `reason`, `owner` (`NONE`, `EXPLORATION`, `DELIVERY`),
`ownership_id`, `map_session_id`.

Fatima grants delivery ownership only with a usable evolving SLAM map, estimated
pose/TF, active Nav2 and operational safety layer. Each dispatch also needs a
resolved destination. Requests may queue before readiness; exploration coverage
thresholds require agreement.

Exactly one owner may submit goals through the shared navigation boundary.
For handover: disable old-owner submissions, finish/cancel its goal, wait for
terminal confirmation, acknowledge quiescence, then issue the new grant.
Readiness loss prevents dispatch and initiates asynchronous cancellation where
required. Cancellation timeout retains ownership and raises an alert; safety
stopping works independently.

## Destinations and path costs

Resolver input: `destination_id`, `map_session_id`. Output: `RESOLVED` with a
`map`-frame pose, map revision and label provenance, or `UNRESOLVED`/`INVALIDATED`
with a reason. Positions use metres, angles radians, orientations normalized
quaternions. There are no known room poses at startup and no pre-built-map/AMCL
startup workflow.

Proposed room association: an operator labels entrances observed in the SLAM map.
Fatima and Abdulmajeed must agree the procedure. Automatic room recognition is
not assumed. Map resets invalidate labels; major map corrections require
revalidation. Simulator ground truth must not supply localisation or silent room
coordinates; any evaluation-only ground truth stays outside controller inputs.

Path-cost query: request/destination ID, estimated start pose, resolved goal, map
revision and query time. Result: `KNOWN` with finite nonnegative cost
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

Proposed operations: asynchronous `submit(request_id, attempt_id, ownership_id,
resolved_goal)` and `cancel(attempt_id)`. Notifications identify run and attempt,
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

## Delivery states and decisions

| Transition | Meaning |
| --- | --- |
| Admission -> `PENDING` | Valid unique request awaiting readiness/selection |
| `PENDING` -> `DISPATCHING` | Slot reserved; awaiting acceptance |
| `DISPATCHING` -> `ACTIVE` | Goal accepted |
| `DISPATCHING` -> `REJECTED` | Definitive rejection; release slot |
| `ACTIVE` -> `DELIVERED` | Matching terminal navigation success; release slot |
| `ACTIVE` -> `FAILED` / `CANCELLED` | Matching terminal abort/cancellation; release slot |
| `DISPATCHING` / `ACTIVE` -> `CANCELLING` | Cancellation requested; retain slot |
| `CANCELLING` -> `CANCELLED` / `FAILED` / `DELIVERED` | Actual terminal result, including races; release slot |
| `CANCELLING` -> `REJECTED` | Definitive rejection while cancellation pending; release slot |
| `PENDING` -> `CANCELLED` | Cancelled before submission |

Terminal requests cannot be silently resurrected. Admission rejection creates an
event, not a delivery state. Transport errors remain nonterminal until reconciled.
Under the simulated-delivery convention, successful arrival counts as delivery;
physical handoff and clinical verification are outside scope. Stale or terminally
rejected, failed or cancelled attempts never count as delivered.

Proposed policy decisions: `CONTINUE`, `WAIT`, `POSTPONE`, `REORDER`, `RETRY`,
`ALERT_STAFF`. `POSTPONED` returns to `PENDING` when eligible, retaining priority.
Retry budgets and timer rules are policy configuration; Nav2 internal recovery
steps do not automatically count as separate task-manager attempts.

## Blockage and logger events

Blockage fields: `run_id`, `observation_id`, `timestamp`, `source`, `status`
(`BLOCKED`, `CLEAR`, `UNKNOWN`), `destination_id`, goal-specific `attempt_id`,
`reason`, expiry, and map revision when relevant. Expired evidence cannot assert
a clear route. Detector thresholds require agreement. Navigation failure alone
cannot identify an obstacle as a person or trolley.

JSON-compatible event envelope: `schema_version` (1), `run_id`, `source`,
`sequence` (increasing per source/run), `timestamp`, `event_type`, applicable
`request_id`/`attempt_id`, and `details`. Sequence disambiguates equal timestamps;
timestamps alone do not impose total ordering across nodes.

Event types: request accepted/duplicate/rejected, state changed, decision, goal
submitted/accepted/rejected, navigation feedback/result, cancellation
requested/confirmed, ownership changed, blockage observed, staff alert,
run started/finished. State details include old/new states and reason; decision
details include policy/configuration and supporting costs/observations. Staff
alerts include reason, relevant IDs, severity and suggested staff action; repeated
evidence must not produce an unbounded stream. Alerts are events for a future
consumer, not an implemented notification service.

Jinda records run manifests and unfinished states as defined in
[experiments](../experiments/README.md). ROS message packages, namespaces, QoS,
logger persistence and alert transport remain integration decisions.

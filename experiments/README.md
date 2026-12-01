# Experiments

Proposed protocol: Jinda owns the logger, fixed-order baseline and runner; Aahana
supplies repeatable scenarios, with Nur helping batch integration. No experiments
or results are available.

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

"" Scenarios and the request sender

Scenario files live in ros2_ws/src/carehome_task_manager/config/scenarios/ (S1 to S6). Each one lists the delivery requests with send times in seconds after delivery readiness, the world to use, and request_timeout_s. All scenarios use 900 s, so the third of three sequential deliveries cannot time out in a clear run.

Scenarios:

- S1, world care_home: clear run; adaptive and baseline should match.
- S2, world care_home_people: walking people (PENDING world not built yet).
- S3, world care_home_blocked: temporary blockage; the sender removes the Room 2 trolley from Gazebo 180 s after the grant (parameters gz_world, default carehome, and trolley_model, default doorway_trolley).
- S4, world care_home_blocked: urgent Room 2 blocked for the whole run.
- S5, world care_home: urgent request arrives 30 s in (a control, because both controllers pick the same order).
- S6, world care_home_all_blocked: all three doorways blocked for the whole run, so nothing can be delivered. Adaptive postpones and retries each request, then fails it with a staff alert at request_timeout_s. Baseline keeps trying the first request and never gives up, because it has no time limit yet.

Scenarios are meant to be run through the experiment runner (experiments/ros_pair.py), which starts the world, grants readiness, applies the scenario's request_timeout_s to the task manager for both controllers, and starts the sender with simulation time. The runner arrives with PR #8; until then scenarios cannot be run end to end. The delivery launch files default to 300 s, so starting a scenario by hand uses a different timeout.

The sender only waits for delivery readiness; something else (the runner, or the mission controller) has to grant it. To run the sender by hand (for debugging):

    ro2 run carehome_task_manager request_sender --ros-args -p scenario:=s4 -p use_sim_time:=true

The sender:

- logs the scenario's world and request_timeout_s at start-up, so a mismatched launch shows in the log;
- refuses to start without simulation time (use -p require_sim_time:=false only with the wall-clock mock);
- refuses pending scenarios unless -p allow_pending:=true is set;
- warns if it starts more than 2 s after the grant;
- logs any request the task manager rejects;
- with -p exit_when_done:=true, waits up tp 5 s for the task manager to reply to every request. 

Exit codes: 0 all requests sent and accepted; 1 a request was rejected or got no reply; 2 configuration error (unknown scenario, wrong clock, pending scenario, invalid file); 3 stopped before all requests were sent.
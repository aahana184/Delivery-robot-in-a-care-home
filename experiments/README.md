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

# Diagnostic missions: why three official missions stopped (6 December 2026)

The five official missions in
[final_missions/2026-12-06-nur](../../final_missions/2026-12-06-nur/README.md) gave 2/5
on `experiments-final` (`993d4d3`). Each of the three failures ended on one of the
mission node's own checks, not on a failed Nav2 goal. Nur's records give these as
check outcomes, not root causes. For 01 and 03 the reason begins "required
navigation/localisation health lost".

| Mission | Check that stopped it | Limit in the code |
| --- | --- | --- |
| 01 | odometry "future-dated" (stamp 0.560 s ahead) | a stamp may be at most 0.5 s ahead of the node's clock (`health.py`) |
| 03 | "ROS clock unavailable or paused" | the node's clock must move within 3 s of wall time (`health.py`) |
| 04 | "readiness changed during grant" | readiness, including the same health check, is re-checked at the grant (`mission_node.py`); which part failed is not logged |

**Hypothesis.** The mission node is single-threaded: its map surveys run on the
same thread that processes `/clock`. During a long calculation its clock stops
moving, so it falls behind the simulator. At the next tick, fresh data can look
"from the future", or the clock can look paused. Load on the computer should make
these calculations longer and the lag larger.

## What was run

Two full missions on `experiments-final` (`993d4d3`). Each used:

- the custom robot, the `care_home` world and S1 requests;
- RViz off and no ROS bag;
- scripted room labels at the fixture positions, sent through the real `label_destination` tool.

The run script printed the revision, and the number of uncommitted files under
`ros2_ws/src`, to the terminal only, so that check is not saved here. The committed
scripts are later copies of the ones used: the runs wrote to
`ros2_ws/log/robot_probe/`, and run 1's probe did not yet record the clock origin.

`scripts/diag_probe.py` recorded the following every second:

- the simulation time and the real-time factor;
- the longest gap between `mission/state` messages, i.e. between mission ticks, which are normally 0.5 s apart;
- the mission node's clock lag.

The lag is measured on each `mission/events` message: the latest simulation time
the probe had seen when the message arrived, minus the event's stamp. The event's
stamp is the node's clock, whose origin was 0.0 in both runs, as the node reports in
`watch.log`. The table uses the largest value in each second that had an event.

The node's clock does not move during a tick, so an event sent at the end of a long
tick carries the clock from the tick's start. This lag therefore includes the tick's
own run time. It is not the same quantity as the 0.5 s stamp check, which runs at
the start of a tick. The probe is also slowed by load on the computer.

The conditions differed between the two runs:

- In **run1-busy**, the computer was also doing other work and was swapping memory.
- In **run2-quiet**, nothing else was running.

## Results

| | run1-busy | run2-quiet | Limit |
| --- | --- | --- | --- |
| Outcome | handover at 243.1 s, 3/3 delivered | handover at 221.3 s, 3/3 delivered | |
| Largest node clock lag | 1.37 s | 0.74 s | 0.5 s (stamp check) |
| Seconds with lag over 0.5 s | 14 | 2 | |
| Longest gap between mission ticks | 2.93 s | 1.23 s | 3.0 s (clock check) |
| Real-time factor, median / 5th percentile | 0.99 / 0.50 | 1.00 / 0.92 | |

The full summary is in `analysis.txt`. Real-time factor is computed per second from
the `/clock` times the probe received, over seconds with an active mission phase.
In run 1 the low values came almost all during exploration. The lowest was 0.01 at
128 s, together with a 1.67 s gap in `/clock` at the probe. Whether the simulator
slowed because of the other load, the mission node's own work or the probe being
delayed was not measured.

**What the evidence shows:**

- **Lag alone does not stop a mission.** Both runs passed 0.5 s of lag many times,
  and no health check failed. Whether a stop happens seems to depend on when a check
  runs relative to a long tick, which was not measured.
- **Mission 01.** The lag is consistent with its stop: its odometry stamp was 0.560 s
  ahead of the node's clock, against a 0.5 s limit.
- **Mission 03.** It stopped on the 3 s clock check. Neither run reached 3 s, but the
  busy run reached 2.93 s between ticks, so a longer stall under the heavier official
  load is possible but not shown.
- **Mission 04.** It stopped on the re-check after the grant. That re-check includes
  the same health check, but which part failed was not logged.

## Limits

- Two runs show the mechanism, not a failure rate.
- The official procedure was not reproduced: RViz with software rendering, a
  30-topic bag, screen capture and agent-chosen labels. Disk space was too low for
  the recording, and the container has no ffmpeg.
- The load on the computer was not measured. It is recorded here only as busy or quiet.

## Possible fix (not applied)

The code is frozen, so this is future work:

1. log which readiness term failed, each tick's duration and the clock lag;
2. let the node's own slow ticks not end a mission (process `/clock` on a
   separate thread, or require a timing fault to persist for more than one tick);
3. after a failed re-check at the grant, return to waiting instead of stopping.

Nav2's collision monitor, the motion-safety layer, would be unchanged.

## Files

- `run1-busy/` and `run2-quiet/` hold, for each run:
  - `probe.jsonl`: the per-second probe;
  - `watch.log`: mission phases, request states and the final mission state;
  - `sender.log`: the request sender, including the grant time;
  - `operator.log`: the scripted labels;
  - `launch.log`: the stack log;
  - `manual-destinations.json`: the accepted labels.
- `analysis.txt`: the output of `scripts/diag_analyse.py` for both runs.
- `scripts/`: the run script and its helpers. Map snapshots from `e2e_snap.py`
  (about 40 MB per run) are not committed.

To repeat a run, work inside the dev container from the repository root
(`/workspaces/Robot-carehome`; the scripts hard-code this path):

```bash
bash experiments/diagnostics/2026-12-06/scripts/diag_mission.sh light 1500
```

The committed script writes to `ros2_ws/log/diagnostics/`, which git ignores. To
summarise any run folder:

```bash
python3 experiments/diagnostics/2026-12-06/scripts/diag_analyse.py <run folder>
```

# Official mission results

Frozen tag: experiments-final; commit `993d4d345f67cdfec36c7ea147eedd452080e2bc`.

| Mission | Outcome | Confirmed handover | Exploration to readiness, sim s | Goals success/abort/cancel/reject | Deliveries /3 planned | Physical rooms /3 planned | Strict ≤0.20 m /observed |
|---|---|---|---:|---|---|---|---|
| mission_01 | failed | False | — | 8/18/0/0 | 0/3 | 0/3 | 0/0 |
| mission_02 | passed | True | 297.046 | 7/12/0/0 | 3/3 | 3/3 | 3/3 |
| mission_03 | failed | False | 339.468 | 13/12/0/0 | 0/3 | 0/3 | 0/0 |
| mission_04 | failed | False | 374.974 | 14/8/0/0 | 0/3 | 0/3 | 0/0 |
| mission_05 | passed | True | 331.642 | 9/20/0/0 | 3/3 | 3/3 | 1/3 |

Confirmed handover: 2/5 (40%). Full verified mission success: 2/5 (40%). Four of five trials reported exploration readiness; readiness alone was insufficient for confirmed handover.
Delivery completion: 6/15 planned (40%), or 6/9 admitted (66.7%). The two confirmed-handover trials completed 6/6 admitted requests. Trial 04 admitted three requests during a transient grant; one remained POSTPONED and two PENDING at termination. They have no successful completion timestamps.
Independent physical arrivals: 6/6 delivered observations. Strict point accuracy: 4/6 sampled arrivals. Trial 05 Room 2 error was 0.203820 m and Room 3 error 0.212732 m, both failing the unchanged 0.20 m check. Validated pose sample ages were 0.004–0.032 simulation seconds.
Exploration: 121 submitted goals, 51 successes, 70 aborts, 0 cancellations and 0 action rejections. There were 8 separate candidate-preflight rejections. Delivery navigation had six successes and one cancellation; no delivery abort was recorded.
Prespecified completed-handover exploration durations (n=2): mean/median 314.344 s; range 297.046–331.642 s. The table also shows the four actually completed exploration-to-readiness intervals, including failed handovers: mean 335.783 s, median 335.555 s, range 297.046–374.974 s. Trial 01 has a 416.816 s censored observation interval and no exploration completion time.
Aggregate metrics are in `aggregate_metrics.json`; CSV values trace to each stopped bag and `offline-mission-audit.json`.

- mission_01: required navigation/localisation health lost; odom missing, stale or future-dated (stamp_age_s=-0.560, received_age_s=0.005).
- mission_03: required navigation/localisation health lost; ROS clock unavailable or paused.
- mission_04: readiness changed during grant; revoke accepted ownership.

Handover and full-mission rates use all five official attempts. Full success requires all three matching delivery/Nav2 successes plus physical room arrivals; strict point accuracy is separate. Delivery completion is reported against 15 planned deliveries and the actually admitted requests separately. Successful arrivals require recorded ground-truth positions inside the appropriate physical room; matching DELIVERED/Nav2 messages alone are insufficient. Point error uses actual operator-labelled poses and frozen same-run startup registration. Pose sample ages are retained per arrival.

Exploration-to-readiness duration spans EXPLORING to exploration_finished. The prespecified confirmed-handover subset and the complete readiness subset are reported separately. Stopped/incomplete exploration has a censored observation interval in the CSV. Mission wall time spans launch to the observed terminal condition, including failed stops; it is not a successful completion time for failed trials. All source event timestamps and clock origins remain in each audit.

Mission_01 received no labels while the requested change to agent-operated labelling was awaiting approval. Its later health stop is retained as an official failure; this operator delay limits procedural comparability. Missions 02–05 use the explicitly approved agent operator, selecting poses independently from each observed live map and publishing once to the existing label tool. All source, configuration, safety, route and readiness checks are unchanged.

Readiness with residuals means known-free routes to all required destinations; it does not mean full mapping. Frontier counts and unknown area are robot-map inventories, not ground-truth coverage. These five trials establish neither statistical significance nor general reliability. Historical six-run results, occupancy-threshold replay and trolley recovery are separate experiments; S1 contains no trolley intervention.

Recording quality: two raw /goal_pose inputs are absent (mission_03 Room 1, mission_05 Room 3). Actual destination files match their SHA256 fingerprints in recorded mission events, and production logs/submission records preserve all 12 accepted labels. No missing input was reconstructed. Mission_02 Room 3 was accepted by production but its helper acknowledgement hit a filesystem read race. Every available canonical map stage passed Fatima's unmodified loader; all 128 adapter results matched recorded action UUID/statuses and all per-source observed event ranges were contiguous.

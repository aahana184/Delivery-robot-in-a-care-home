# Supplementary mission_06 — reported separately

The original five official trials remain unchanged: **2/5 full successes and confirmed handovers (40%)**. Mission_01 remains an official failed attempt. Missions_02–05 were already completed and were not repeated. Mission_06 is one additional observation, outside that denominator.

Frozen commit: `993d4d345f67cdfec36c7ea147eedd452080e2bc`. The same retained container, built workspace, custom robot, world, mission defaults and approved agent-operated labelling procedure were used. No existing code, configuration or experimental parameter was edited; no rebuild was performed.

| Measure | Supplementary mission_06 |
|---|---|
| Overall result | Passed: genuine handover and 3/3 deliveries with physical room arrivals |
| Exploration | 268.534 simulation seconds |
| Exploration goals | 20 attempted; 10 succeeded; 10 aborted; 0 cancelled; 0 action-rejected |
| Exploration start / finish | 18.116 / 286.650 absolute simulation seconds |
| Confirmed handover | 288.092 absolute simulation seconds |
| S1 order | Room 2/P3 → Room 1/P2 → Room 3/P1 |
| Delivered and physical arrivals | 3/3 admitted requests; 3/3 inside correct physical rooms |
| Strict sampled point accuracy | 1/3 within 0.20 m |
| Residual inventory at readiness | 402 frontier cells; 20.8325 m² unknown in the robot map |
| Wall time launch → terminal observation | 524.127 s |
| ROS recording | 170648652 bytes; mission_06/bag |

| Delivery | Completion, absolute sim s | Sampled target error | Inside room | Strict ≤0.20 m |
|---|---:|---:|---|---|
| Room 2 | 343.582 | 0.241246 m | Yes | Fail |
| Room 1 | 405.602 | 0.178275 m | Yes | Pass |
| Room 3 | 495.680 | 0.289063 m | Yes | Fail |

All three labels were selected from observed free interiors, rechecked for the unchanged 0.62 m disc and accepted through the existing tool without a fresh approval request. Room 2 initially had no sufficiently clear observed candidate, so exploration was allowed to reveal it. That was perception-driven waiting, not an approval or interface interruption. All three helper acknowledgements completed, and all three raw /goal_pose messages are present. The destination file also matches its fingerprint in recorded mission events.

All 23 adapter results match recorded Nav2 action UUID/status evidence, with no observed per-source DecisionEvent sequence gaps. The bag was fully traversed, the original full-mission video fully decoded, and three canonical map stages passed Fatima's unchanged loader. Same-run registration and actual labels are retained. Physical target samples preceded DELIVERED by 0.012–0.028 simulation seconds. No missing data was reconstructed.

## Interpretation

Mission_06 completed successfully under the pre-approved, uninterrupted agent-operated workflow. Precise physical positioning remained limited: Rooms 2 and 3 exceeded the strict 0.20 m check. Mission success uses the original criterion of three deliveries plus physical room arrivals, with point accuracy reported separately.

Mission_01 stopped on an odometry health rejection after a 416.816 s incomplete exploration observation and received no labels while approval was pending. Its observation is not a successful completion time and is not replaced by mission_06. One unmatched supplementary run cannot establish that the earlier approval delay caused the failure or prove a reliability improvement; realised exploration, labels and timing differ. The original five-trial rates remain 2/5 (40%), and no pooled six-trial success rate is reported.

## Evidence

- [Supplementary CSV](supplementary_results.csv) and [metrics/provenance](supplementary_metrics.json).
- [Original five-trial results](experimental_summary.md) remain the primary evaluation.
- Full raw evidence: `mission_06/`; Fatima's separate supplementary dataset: `fatima_evaluation_bundle/mission_06/`.
- The existing edited presentation demo remains mission_02 only and was not changed or combined with this run.

## Exact label selection and submission

The operator inspected the retained live SLAM plots: Room 1 was the lower eastern resident room, Room 2 the middle eastern room and Room 3 the upper eastern room. Within each visually identified observed interior, the existing candidate helper ranked known-free cell centres by distance from nonfree cells and checked the frozen Grid.clear implementation. Each selected point was rechecked against a fresh map for the required 0.62 m clear disc. Room 2’s earlier empty candidate result was retained and exploration continued before a fresh observed-map selection.

The existing label tool was armed for each room. The existing submission helper published one volatile geometry_msgs/PoseStamped on /goal_pose in frame map, with yaw 0, through the same production label_destination subscriber used by RViz 2D Goal Pose. This was message-equivalent label input; the agent did not enact mouse gestures. Production session, freshness, destination, route, readiness and safety validation remained active. The exact messages, selection maps, candidate bounds and acceptance files are in mission_06/label-selection/ and label-history/.

| Label | Observed-map x (m) | Observed-map y (m) | Published sim time (s) |
|---|---:|---:|---:|
| Room 1 | 5.666733106168 | -0.006642499997 | 117.162 |
| Room 2 | 5.627081151697 | 4.006793510746 | 275.310 |
| Room 3 | 5.727081153187 | 8.256793574076 | 281.084 |

These are SLAM-map coordinates selected from observations. Ground truth was used afterwards for independent arrival evaluation, not for choosing destination poses. The final destination-file SHA-256 is efe62762138cf22dc77c74e2226edfa69c262b823ed4937abde364c65790d97a and matches the fingerprint in recorded mission events.

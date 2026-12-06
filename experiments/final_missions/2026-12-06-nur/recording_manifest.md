# Recording manifest

All five official attempts were recorded on 6 December 2026. Each recorder and the genuine desktop capture started before mission launch. The frozen ROS environment was built once and reused. MCAP uses simulation timestamps; wall dates and process start/stop times are in each manifest.

| Mission | Bag bytes | Bag MiB | Outcome | Canonical map stages | Raw label-input gaps |
|---|---:|---:|---|---|---|
| mission_01 | 179568013 | 171.25 | failed | termination | none |
| mission_02 | 181018817 | 172.63 | passed | exploration-end, handover, termination | none |
| mission_03 | 139545090 | 133.08 | failed | exploration-end, termination | room_1 |
| mission_04 | 155114573 | 147.93 | failed | exploration-end, termination | none |
| mission_05 | 179068319 | 170.77 | passed | exploration-end, handover, termination | room_3 |

Total bag bytes: 834314812. Each bag was stopped cleanly, read end-to-end and checked for required topics. All 128 adapter results match their recorded Nav2 action UUID/status; each per-source DecisionEvent sequence is contiguous within its observed range. This does not assert zero loss on every topic.

Exact recorder and launch commands are in each `manifest.json` under `processes`. Requested topics: `/clock`, `/scan`, `/odom`, `/tf`, `/tf_static`, `/pose`, `/map`; `/mission/events`, `/mission/state`, `/mission/tf_ownership`, `/mission/path_validation`, `/mission/validated_path`, `/mission/preflight_path`, `/mission/transition_state`, `/transition_controller/events`; `/plan`, `/received_global_plan`, `/navigate_to_pose/_action/status`, `/navigate_to_pose/_action/feedback`; `/cmd_vel_nav`, `/cmd_vel_smoothed`, `/cmd_vel`, `/collision_monitor_state`; `/delivery/requests`, `/delivery/events`, `/delivery/status`, `/delivery/ownership`, `/delivery/blockage`; `/goal_pose`, `/simulation/ground_truth`.

Actual message types and counts are in `bag-info.txt` (including advertised zero-count topics) and `topic_manifest.json` / the audit (observed messages). MCAP action message-definition warnings were retained; decoding used the installed frozen Jazzy interfaces and succeeded. Optional collision-monitor/blockage topics may be empty before delivery or throughout a run. No intervention or continuous physical-clearance claim follows from those topics. Large diagnostic costmap streams were deliberately omitted.

Map exports are lossless OccupancyGrid JSON and trinary PGM/YAML. Canonical `*-map-verified.*` exports use the latest map with receipt and header no later than the source exploration-finished, confirmed DELIVERING, final DELIVERED or STOPPED event. Map receipt/header/cutoff stamps are explicit. Live observer snapshots are separately preserved. Failed-trial map receipt-clock derivations are retained in `map-derivation-history/`, with the canonical files corrected to source STOPPED timestamps.

Startup registration uses the earliest recorded stationary same-stamp simulator pose and map-to-base TF before the first navigation goal; no later fitting was applied. Ground truth was recorded for offline evaluation only. Every map stage passed Fatima's unmodified load_map helper, and one existing mapping-completeness CLI was smoke-checked with absolute paths and measured offsets. The smoke result is not Nur's final mapping analysis.

All 12 accepted labels are preserved in actual destination files, label-history and submission records. Their file SHA256 fingerprints match recorded mission events. Two accepted raw /goal_pose messages are absent: mission_03 Room 1 and mission_05 Room 3. These gaps are disclosed in actual-label-validation.json; no messages were reconstructed or inserted into a bag. Mission_02 Room 3 was accepted by production, while its helper acknowledgement encountered a filesystem read race. The production log, actual destination update, recorded input and mission fingerprint confirm it.

Agent-operated labels were selected from each observed map. Trials 02–03 used visual coordinate selection and a current frozen Grid.clear check. Trials 04–05 additionally ranked free points within visually identified room interiors with a read-only clearance helper. All submissions used the existing production tool; no fixture/world target poses, direct destination edits, navigation commands or readiness grants were used. A rejected freshness input in mission_04 was retained and retried only after normal subscription settling.

The original screen files are per-mission screen-original.mkv. Each passed full FFmpeg decoding. demo/mission_02-original.mkv is a hardlink to the first verified successful full recording. The edited presentation-demo.mp4 is 211.96 s (3 min 31.96 s), H.264, yuv420p, 1280x800, 25 fps; it passed full decoding and visual caption review. It contains only mission_02, with 3.5x exploration and 2x delivery explicitly labelled. edit-plan.json and ASS/chunk commands preserve the edit decisions. Labels were submitted off-screen through the equivalent production interface; captions identify the recorded acceptances, without reconstructed mouse gestures.

Initial free storage was about 31 GiB; after setup, at least 16 GiB remained, and later checks showed about 20 GiB. Raw bags/maps are hard-linked into Fatima's package, not copied twice. No historical evidence, image, backup or stash was deleted. No Google Drive upload occurred.

## Supplementary mission_06 — separate recording

The supplementary attempt used the same retained built environment, frozen configuration, recording profile and approved label procedure. It is excluded from the original five-trial totals above. Its bag is 170648652 bytes. Three map stages passed the unchanged loader, all three raw label inputs are present, actual destination bytes match recorded hashes, and all 23 adapter results match recorded action UUID/status evidence. The full original video passed decoding. Full data are in mission_06/ and the separately labelled fatima_evaluation_bundle/mission_06/. No code or experimental parameters were changed.

# Nur's final autonomous mission evidence

Nurmuhammad Nazmi · University of Birmingham Intelligent Robotics · 6 December 2026

The five official fresh S1 missions achieved **2/5 confirmed handovers and 2/5 full mission successes (40%)**. Mission_01 is retained as the first failed attempt. A separately approved supplementary mission_06 passed handover and all three deliveries; it is excluded from the original five-trial denominator.

Every attempt used `experiments-final` at commit [`993d4d345f67cdfec36c7ea147eedd452080e2bc`](https://github.com/aahana184/Delivery-robot-in-a-care-home/commit/993d4d345f67cdfec36c7ea147eedd452080e2bc), the custom robot, fresh SLAM state and unchanged production configuration. This publication adds results and offline evaluation material only.

## Final demonstration

[Watch presentation-demo-v2.mp4 — 2 minutes 55 seconds](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing). The 1920×1080 edit uses only mission_02 footage recorded on `experiments-final` at `993d4d345f67cdfec36c7ea147eedd452080e2bc`. It shows 3/3 physical room arrivals; the official five-mission full-success rate remains 2/5 (40%). [Video and thumbnail provenance](demo/video-v2-provenance.json) records the local file hash and extracted frame.

## Official and supplementary outcomes

| Official attempt | Outcome | Confirmed handover | Deliveries | Independent room arrivals |
|---|---|---|---:|---:|
| mission_01 | Failed: odometry health guard | No | 0/3 | 0/3 |
| mission_02 | Passed | Yes | 3/3 | 3/3 |
| mission_03 | Failed: clock health guard after readiness | No | 0/3 | 0/3 |
| mission_04 | Failed: readiness changed during ownership grant | No | 0/3 | 0/3 |
| mission_05 | Passed | Yes | 3/3 | 3/3 |

Official deliveries completed: 6/15 planned, 6/9 actually admitted, and 6/6 after confirmed handover. Mission_04 admitted three requests during a transient grant and left them incomplete. The six delivered observations were inside the correct rooms; 4/6 met the separate strict sampled 0.20 m point tolerance. Exploration submitted 121 goals: 51 succeeded and 70 aborted. Completed-handover exploration duration (n=2) had mean and median 314.344 simulation seconds, range 297.046–331.642 s. Failed or censored observations are retained separately.

| Supplementary observation | Outcome | Exploration duration | Deliveries / physical room arrivals | Strict point tolerance |
|---|---|---:|---|---|
| mission_06 | Passed, confirmed handover | 268.534 sim s | 3/3 and 3/3 | 1/3 within 0.20 m |

Mission_06 assessed one attempt without another approval wait or interface interruption. It cannot isolate the cause of mission_01's failure or establish improved reliability. No pooled six-trial rate is reported.

## Review and reproduce

- [Official CSV](mission_results.csv), [official aggregate metrics](aggregate_metrics.json) and [definitions/results/limitations](experimental_summary.md).
- [Separate supplementary CSV](supplementary_results.csv), [metrics](supplementary_metrics.json) and [exact selection/submission procedure](supplementary_summary.md).
- [Observed failures, source times and reproduction commands](abdulmajeed_failure_note.md). These are observed guard outcomes; root causes have not been established.
- [Recording manifest](recording_manifest.md), [shared evaluation bundle and raw media availability](RAW_RECORDINGS.md), [raw media checksums and sizes](raw_media_manifest.csv).
- [Reproducibility instructions](REPRODUCIBILITY.md), [resolved configuration](configuration/frozen_configuration.json), [environment commands](configuration/execution_commands.md) and [provenance](provenance.md).
- [Report contribution](report_update.md), [supplementary report addendum](report_supplementary_addendum.md), [presentation script](presentation_script.md), [viva preparation](viva_questions.md) and [prepared Fatima handover](fatima_handover.md).
- [Official archive verification](final_verification.json), [supplementary verification](supplementary_verification.json), [publication checks](publication_verification.json), [export provenance](export_manifest.json) and [published-file checksums](SHA256SUMS).

Each `mission_0N/` contains its exact process manifest, source audit, same-run registration, topic inventory, result/action cross-checks, available actual labels, runtime query records and canonical map stages. Canonical JSON preserves occupancy values; PGM/YAML supports the existing mapping tools. Only recorded stages are supplied: failed trials have no invented handover maps. These directories are compact evidence extracts and do not contain the MCAP data needed for replay.

Room labels were selected by the explicitly approved Codex agent operator from each run's observed live SLAM grid and submitted through the production `/goal_pose` → `label_destination` interface, with a 0.62 m known-free disc and all validation retained. This was equivalent message input to RViz 2D Goal Pose; it was not automatic room recognition or reconstructed mouse interaction. Mission_01 received no labels while that operator change awaited approval. The procedure and this comparability limitation remain disclosed. No ground-truth/fixture destinations, manual driving or manual readiness grants were used. Ground truth was used afterwards to evaluate arrival.

Two original raw label-topic messages are absent (mission_03 Room 1, mission_05 Room 3). Actual destination files match fingerprints in recorded mission events, with production acceptance and submission records retained. Mission_02 Room 3 was accepted although its helper acknowledgement encountered a filesystem race. These limitations are preserved. Strict positioning misses, residual unexplored space and the small sample preclude claims of general reliability, adaptive superiority or a quantitative 8 m versus 3.5 m LiDAR advantage.

## Observed map figures

These are unchanged live-map figures used for semantic labelling, not final coverage measurements. White is observed free floor, black is occupied and grey is unknown; axes use the run's SLAM map frame.

![Official mission_02 observed map during Room 3 selection](figures/mission_02-observed-room3.png)

![Supplementary mission_06 observed map before Rooms 2 and 3 submissions](figures/mission_06-observed-rooms23.png)

## Publication scope and attribution

Nurmuhammad Nazmi's experimental contribution covers mission execution/validation, evidence preparation and report/presentation material, with Codex assisting orchestration, the approved semantic labels and curation. SLAM Toolbox/Nav2 provide mapping/navigation; the frozen repository identifies the student-developed integration and exploration/task-management work. Fatima retains final mapping/localisation analysis and Jinda the comparative delivery analysis.

The raw archive remains external and unchanged. No bag, video, build/install/log directory, saved SLAM state, credential or large event stream is committed here. Existing historical experiments are separate. Imported archive documents retain their original archive-relative paths; use RAW_RECORDINGS.md to locate files beyond this compact extract. The published file checksum set and the full archive checksum set have separate roots, described in REPRODUCIBILITY.md. [Fatima's evaluation bundle is now shared](RAW_RECORDINGS.md). Its public listing includes all six mission recordings and evaluation inputs. Archived handover/provenance documents retain the earlier pre-sharing status. The [final demonstration video is now shared](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing); sharing of the original unedited screen recordings remains unverified.

Archived CSVs and command outputs retain their exact original bytes, including line endings and output whitespace. Directory-local Git attributes preserve that formatting and mark the long generated occupancy arrays for folding in GitHub review. Exact duplicate label-history copies and incidental desktop screenshots are omitted from this extract; every original remains in the complete archive.

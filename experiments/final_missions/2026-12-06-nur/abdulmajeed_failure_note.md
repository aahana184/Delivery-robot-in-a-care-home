# Failure note ready for Abdulmajeed

The five official fresh S1 attempts at `experiments-final` (`993d4d345f67cdfec36c7ea147eedd452080e2bc`) are complete. Missions 02 and 05 passed; 01, 03 and 04 failed. The frozen implementation was not repaired, and failed attempts were not replaced. Please investigate the preserved health/grant failures separately from this evaluation.

| Trial | Recorded source simulation time | Exact observed failure |
|---|---:|---|
| mission_01 | 431.960 s | `required navigation/localisation health lost`; `odom missing, stale or future-dated (stamp_age_s=-0.560, received_age_s=0.005)` |
| mission_03 | 354.584 s | `required navigation/localisation health lost`; `ROS clock unavailable or paused` after exploration reported residual readiness |
| mission_04 | 396.196 s | `readiness changed during grant; revoke accepted ownership`; destination validation reported `waiting for fresh dual-grid route validation before handover` |

These are recorded guard/reconciliation outcomes, not established root causes. Mission_01 had no labels while the operator change was awaiting approval. All labels were accepted in 03–04. In 04, ownership was accepted at 394.838 s, three S1 requests were admitted at 395.400–395.404 s, the Room 2 goal was submitted at 395.482 s, ownership was revoked at 395.698 s and Nav2 confirmed cancellation at 395.724 s. No confirmed mission DELIVERING phase occurred. Final request states were POSTPONED, PENDING and PENDING.

The exact launch, recorder, sender and label commands, environment and process times are in each `manifest.json`. Relevant source records are `mission.log`, `mission-events.jsonl`, `delivery-events.jsonl`, `terminal.json`, `result-status-crosscheck.json` and the readable bag. All adapter results match recorded action UUID/statuses; per-source DecisionEvent sequences are contiguous. Root-cause diagnosis was deliberately not extended during the frozen evaluation.

The observed launch configuration was:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/Robot-carehome/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=carehome-final-mission_03
export CAREHOME_LOG_DIR=/evidence/mission_03/task-manager
ros2 launch carehome_navigation mission.launch.py \
  robot:=carehome_delivery_robot world:=care_home gui:=false rviz:=true \
  policy_mode:=adaptive destinations_file:=/evidence/mission_03/manual-destinations.json
```

The existing sender was `ros2 run carehome_task_manager request_sender --ros-args -p use_sim_time:=true -p scenario:=s1 -p exit_when_done:=true`. Labels used the unchanged `label_destination --robot carehome_delivery_robot --room <room> --file <current-run-file>` mechanism with observed map inputs. Use a new, explicitly diagnostic output directory/partition for any reproduction; the five official IDs are preserved and must not be reused. Timing-dependent recurrence is not guaranteed by these commands.

This note is prepared, not sent. The environment image, package versions, patched SLAM identity and original historical evidence references are preserved with the dataset.

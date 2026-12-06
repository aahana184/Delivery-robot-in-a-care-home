# Reproducing and checking these results

Use the exact frozen source, not whichever revision main points to later:

```bash
git fetch origin tag experiments-final
git worktree add --detach /absolute/path/to/carehome-frozen 993d4d345f67cdfec36c7ea147eedd452080e2bc
git -C /absolute/path/to/carehome-frozen rev-parse HEAD
git -C /absolute/path/to/carehome-frozen status --porcelain
```

The hash must match and the frozen worktree must be clean. Build/launch only from that isolated source. The results branch itself is documentation/evidence and should not be used as the simulation source. Do not rerun or overwrite any of the six preserved IDs. A future reproduction needs a new diagnostic ID and output directory; its outcome is a separate experiment.

## 1. Verify the published extract

From this directory, on macOS:

```bash
shasum -a 256 -c SHA256SUMS
```

On Linux, use `sha256sum -c SHA256SUMS`. This manifest covers the compact extract, including the unchanged offline analysis snapshots and archived checksum manifests, and excludes itself. It does not expect bags or videos here. `export_manifest.json` maps each copied file to its original archive path and checksum. `publication_verification.json` records the publication checks; the two earlier final_verification records describe collection finalisation before this PR.

A Python 3 environment with NumPy can check all fourteen canonical map stages with Fatima's unchanged loader, without ROS or the raw bags:

```bash
python3 - /absolute/path/to/carehome-frozen "$PWD" <<'PYMAP'
import pathlib, sys
sys.path.insert(0, sys.argv[1] + '/experiments/autonomous_mapping_evaluation')
from load_maps import load_map
count = 0
for run in sorted(pathlib.Path(sys.argv[2]).glob('mission_0[1-6]')):
    for path in sorted(run.glob('*-map-verified.json')):
        result = load_map(run, map_filename=path.name,
                          alignment_filename='offline-alignment.json')
        print(run.name, path.name, result['grid'].shape, result['world_from_map'])
        count += 1
assert count == 14, count
PYMAP
```

Map availability is 1/3/2/2/3 stages for official missions 01–05 and three stages for supplementary 06. `fatima-compatibility.json` records header/receipt cutoffs for each stage. PGM and YAML are exports of those JSON grids. Grey/unknown cells remain unknown and are never counted as observed free space.

## 2. Verify the external recordings

Obtain the full archive or the relevant files through [RAW_RECORDINGS.md](RAW_RECORDINGS.md). The local collection root, available evaluation-bundle and final-demonstration links, and remaining unverified original-recording links are there. The shared folder contains `fatima_evaluation_bundle/`; verify a downloaded bundle with its own `SHA256SUMS` from that directory. The full-archive/raw-media commands below also expect files outside the evaluation bundle, including videos, so the bundle alone cannot satisfy those manifests. Preserve the archive's layout. From its evidence root, verify either the complete original archive manifest or the smaller raw-media manifest copied from this publication:

```bash
cd /absolute/path/to/full-archive/evidence
shasum -a 256 -c /absolute/path/to/published-extract/checksums/raw-media-SHA256SUMS
# If all regular archive files, including Fatima's package, were copied:
shasum -a 256 -c /absolute/path/to/published-extract/checksums/archive-SHA256SUMS
```

The archive manifest excludes the retained environment build cache. Missing files indicate an incomplete download; the Git extract alone cannot satisfy either external manifest. The MCAP sizes in raw_media_manifest.csv are individual recording-file bytes; bag-info.txt provides message types, counts and time bounds. Metadata YAML is included here for inspection, but MCAP data are required to open the recording.

In the built ROS 2 Jazzy environment, source `/opt/ros/jazzy/setup.bash` and the frozen workspace's `ros2_ws/install/setup.bash`, then run:

```bash
ros2 bag info /absolute/path/to/full-archive/evidence/mission_02/bag
ffmpeg -v error -i /absolute/path/to/full-archive/evidence/mission_02/screen-original.mkv -f null -
ffmpeg -v error -i /absolute/path/to/full-archive/evidence/demo/presentation-demo-v2.mp4 -f null -
```

An empty FFmpeg error stream and zero exit status indicate full decoding. Repeat the original-video check for the other five recordings if independently auditing the full archive. Startup registration must be present: recording began before motion and initial mapping.

## 3. Recompute the official five from raw bags

The collection used Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and the pinned/patched SLAM Toolbox source prepared by the frozen `.devcontainer/prepare_slam.py`. The image ID, installed package versions, SLAM revision/patch hashes and actual runtime queries are in `configuration/`. The sensor and loaded SLAM range were both 8 m; the shared YAML's 3.5 m value was overridden by the custom-robot launch. The runtime query is authoritative. The same already-built environment served all six attempts. Rebuilding against current package repositories may yield different dependencies; the recorded image identity/package inventory documents the environment actually used.

[configuration/execution_commands.md](configuration/execution_commands.md) preserves the exact Docker/build commands, mount points, resource limits, display settings and ROS isolation used during collection. Those original collection paths may differ from a reviewer's paths. Use a fresh scratch evidence directory at `/evidence` and the exact built source at `/workspaces/Robot-carehome` inside the container. Keep the original archive read-only. Copy the six run directories and `analysis/` into the scratch evidence directory before mounting it; the full bags, manifests, actual labels and terminal records must be present.

The supplied Python snapshots derive output files and event streams, so run them only against the scratch copy. With ROS and the built frozen workspace sourced, run inside that container:

```bash
for run in mission_01 mission_02 mission_03 mission_04 mission_05 mission_06; do
  python3 /evidence/analysis/audit_bag.py "/evidence/$run"
  python3 /evidence/analysis/verify_result_statuses.py "$run"
done
python3 /evidence/analysis/verify_termination_maps.py mission_01 mission_03 mission_04
python3 /evidence/analysis/summarise.py
```

`audit_bag.py` fully traverses the MCAP, exports DecisionEvents, reconstructs same-run registration and canonical maps and verifies arrivals. `verify_result_statuses.py` joins adapter result attempt IDs to recorded accepted action UUIDs/statuses and checks observed event ranges. The failed-trial map step uses the source STOPPED timestamp, not a later observer receipt. `summarise.py` considers only missions 01–05, even when 06 is present. Compare scratch mission_results.csv and aggregate_metrics.json with the preserved originals here. This regenerates derived evidence; it does not launch the robot, modify production code or replay labels into a live system.

Keep simulation absolute seconds, event-relative seconds plus their recorded clock origins, and UTC wall time separate. Every audit records both event clock origins. ROS bag absolute simulation stamps display a 1970 epoch; that is not the wall recording date. In the official CSV, exploration_duration_sim_s is the prespecified confirmed-handover subset; exploration_to_readiness_sim_s also records completed exploration in failed-handover trials. Mission_01's observed_until_stop_sim_s is censored and must never be treated as a successful completion duration.

## 4. Recalculate and keep the supplementary observation separate

The sixth audit uses the same checks as the original five. Its separate CSV/JSON report is not generated by summarise.py. The following independent check demonstrates its primary derived quantities from the retained audit:

```bash
python3 - "$PWD" <<'PYCHECK'
import csv, json, pathlib, sys
root = pathlib.Path(sys.argv[1])
a = json.loads((root/'mission_06/offline-mission-audit.json').read_text())
r = list(csv.DictReader((root/'supplementary_results.csv').open()))
assert len(r) == 1 and r[0]['mission_id'] == 'mission_06'
assert a['handover'] and a['full_mission_success']
assert a['delivered_count'] == 3 and all(a['matching_nav2_success'])
arrivals = list(a['physical_arrivals'].values())
assert len(arrivals) == 3 and all(x['observation_valid'] and x['inside_room'] for x in arrivals)
assert sum(x['within_strict_0_20_m'] is True for x in arrivals) == 1
assert a['exploration_goal_results_by_nav2_status'] == {'4': 10, '6': 10}
assert abs(a['exploration_duration_sim_s'] - 268.534) < 1e-9
print('Supplementary only:', a['exploration_duration_sim_s'], 'sim s; 3 room arrivals, 1 strict point pass')
original = json.loads((root/'aggregate_metrics.json').read_text())
assert original['official_attempts_accounted_for'] == 5
assert original['full_mission_successes'] == 2
assert original['full_mission_success_rate'] == 0.4
PYCHECK
```

Supplementary request order was Room 2/P3, Room 1/P2, Room 3/P1. Delivery completions were 343.582, 405.602 and 495.680 absolute simulation seconds; handover occurred at 288.092. Point errors were 0.241246, 0.178275 and 0.289063 m respectively. Exploration began at 18.116 and ended at 286.650; subtraction gives 268.534 s. The separate 7 candidate-preflight rejections are not action rejections. Protocol and source fingerprints are in mission_06/protocol.json.

## 5. Mapping evaluation and labelling reproduction

Apply Fatima's existing mapping pipeline with the supplied same-run registration and actual labelled poses. Run the wrapper inside the Ubuntu Jazzy container with Bash 5 and the existing Python tool dependencies (NumPy, PyYAML, SciPy, Matplotlib):

```bash
bash analysis/evaluate_mapping.sh /absolute/path/to/carehome-frozen   "$PWD/mission_02" handover /absolute/path/to/new-mapping-output mapping_completeness
```

The unchanged wrapper's nested heredoc/process-substitution syntax passes Ubuntu Bash 5.2.21 but fails macOS's system Bash 3.2 parser. Use the recorded Ubuntu environment for that wrapper; the standalone map-loader command above works with Python/NumPy on macOS. No wrapper or frozen evaluation code was edited.

Other supported CLI tools are compare_maps, mapping_accuracy, occupancy_agreement and dimension_accuracy; use distinct output directories for every run, stage and tool. The wrapper requires negligible map/world yaw because those legacy CLIs are translation-only; the full-planar loader above accepts the recorded yaw. Historical `custom_robot_*` executables and the old localisation evaluator may hard-code historical paths, offsets or fixture goals. These must not be treated as evaluation of this dataset. Fatima retains the final mapping/localisation analysis; no such analysis is claimed by this PR.

For a separately authorised future live diagnostic mission, use the frozen quick start and original process command arrays in each manifest. Essential collection commands were:

```bash
ros2 launch carehome_navigation mission.launch.py   robot:=carehome_delivery_robot world:=care_home gui:=false rviz:=true   policy_mode:=adaptive destinations_file:=/evidence/NEW_DIAGNOSTIC_ID/manual-destinations.json
ros2 run carehome_task_manager request_sender --ros-args   -p use_sim_time:=true -p scenario:=s1 -p exit_when_done:=true
ros2 run carehome_navigation label_destination --robot carehome_delivery_robot   --room room_1 --file /evidence/NEW_DIAGNOSTIC_ID/manual-destinations.json   --ros-args -p use_sim_time:=true
```

Commands run in separate sourced shells with the same unique GZ_PARTITION, ROS_DOMAIN_ID and display environment. Start recorder/observer/S1 sender before mission launch, as ordered in the manifest. Repeat the label tool sequentially for Rooms 2 and 3, each only after seeing the room. Never load the archived destinations into a future run: select new poses from its own observed map. The approved agent procedure visually identified room interiors, checked a 0.62 m known-free disc and published one volatile map-frame PoseStamped to `/goal_pose` with the real label tool armed. The archived submissions provide exact messages/timestamps, acceptance records and candidate bounds. Labels were not ground-truth targets and no robot-driving command was sent. The unchanged mission then required same-session labels, live route validation and autonomous readiness/ownership handover.

Do not use `experiments.ros_pair` to claim reproduction of these missions: that runner is delivery-only and uses fixtures/manual readiness. No code, configuration, budget or safety checks were changed for these six missions. Approval timing, realised maps, selected labels and scheduling vary, so command reproduction does not guarantee an identical trajectory or outcome. Historical trolley/threshold experiments and matched baseline comparisons remain separate.

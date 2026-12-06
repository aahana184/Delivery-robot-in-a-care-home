# Offline analysis snapshots

These four Python files and the mapping wrapper are byte-identical copies of existing external collection/evaluation utilities. They do not change the frozen robot or production configuration. Source hashes and original archive paths are in ../export_manifest.json.

- audit_bag.py traverses a closed MCAP, exports events/maps, recovers the earliest eligible stationary registration, matches delivery/navigation results and samples ground-truth arrivals against physical room bounds and actual labelled poses.
- verify_result_statuses.py independently joins accepted action UUIDs to recorded action statuses, checks per-source sequence continuity and records latest request states.
- verify_termination_maps.py selects failed-trial termination maps using the source STOPPED event cutoff.
- summarise.py derives the original five CSV/aggregate files only. It never includes mission_06. It also regenerates the original five summary; do not run it over curated publication files.
- evaluate_mapping.sh invokes Fatima's unchanged mapping CLIs with absolute map paths and measured translation. It refuses materially rotated registration.

Run derivation utilities only on a scratch copy under /evidence, with the exact frozen built source at /workspaces/Robot-carehome and ROS 2 Jazzy/custom interfaces sourced. They write derived files and event streams. The original archive and Git extract should remain read-only. See ../REPRODUCIBILITY.md for commands, dependencies and the separate supplementary calculation. A successful bag audit establishes data readability, not that the mission passed.

The mapping shell wrapper requires Ubuntu Bash 5; macOS system Bash 3.2 fails its nested-heredoc syntax. This interpreter difference was checked during publication and the snapshot remains unchanged.

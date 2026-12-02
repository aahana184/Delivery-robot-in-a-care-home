#!/usr/bin/env bash
# End-to-end adaptive delivery with live blockage detection: Gazebo + SLAM + Nav2
# + task manager (adaptive) + blockage detector.
#   bash simulation/verify_delivery_blockage.sh                 # trolley blocks urgent Room 2
#   SCENARIO=clear bash simulation/verify_delivery_blockage.sh  # no trolley: no false alarms
#   RVIZ=true bash simulation/verify_delivery_blockage.sh
# Run inside the sourced Dev Container from the repository root.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
scenario="${SCENARIO:-blocked}"
if [ "$scenario" = clear ]; then
  # Three deliveries one after another must not run into the 300 s request
  # timeout, which counts from admission.
  world=care_home; launch_args="request_timeout_s:=900.0"
else
  world=care_home_blocked; launch_args=""
fi
# EXTRA_LAUNCH_ARGS adds launch arguments, e.g. EXTRA_LAUNCH_ARGS="doorway_look_first:=true".
WORLD="$world" LAUNCH=delivery_navigation.launch.py LAUNCH_ARGS="$launch_args ${EXTRA_LAUNCH_ARGS:-}" \
  CHECK=delivery_blockage_check CHECK_ARGS="--scenario $scenario" ROOM="${ROOM:-room_2}" \
  exec bash "$here/verify_navigation.sh"

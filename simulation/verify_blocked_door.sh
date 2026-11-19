#!/usr/bin/env bash
# Safety check: the trolley blocks Room 2's doorway. Nav2 must give up on Room 2
# by itself without touching the trolley, then still reach Room 1.
# Run inside the sourced Dev Container from the repo root:
#   bash simulation/verify_blocked_door.sh
#   RVIZ=true bash simulation/verify_blocked_door.sh
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORLD=care_home_blocked CHECK=blocked_door_check ROOM="${ROOM:-room_2}" \
  exec bash "$here/verify_navigation.sh"

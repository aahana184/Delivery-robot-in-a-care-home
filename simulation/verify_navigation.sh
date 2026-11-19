#!/usr/bin/env bash
# First Nav2 target: fresh SLAM + Nav2 drives the robot from the nurse station
# into one resident room. Run inside the sourced Dev Container from the repo root:
#   bash simulation/verify_navigation.sh            # Room 2, headless
#   ROOM=room_1 GUI=true bash simulation/verify_navigation.sh
# CHECK selects the check script (default navigate_to_room); see verify_blocked_door.sh.
set -eo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/ros2_ws/install/setup.bash"
cd "$repo_dir"

export ROS_DOMAIN_ID="${CAREHOME_NAV_TEST_DOMAIN_ID:-88}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="carehome-nav-$(date +%s)-$$"
room="${ROOM:-room_2}"
world="${WORLD:-care_home}"
log_dir="$(mktemp -d "$repo_dir/ros2_ws/log/navigation-check.XXXXXX")"

# Ask the network directly: the ros2 daemon caches nodes from a run that just
# ended and would report the domain as busy for a while.
ros2 daemon stop >/dev/null 2>&1 || true
if [ -n "$(timeout 8 ros2 node list --no-daemon --spin-time 2 2>/dev/null)" ]; then
  echo "ROS domain $ROS_DOMAIN_ID is busy; set CAREHOME_NAV_TEST_DOMAIN_ID to a free one." >&2
  exit 2
fi

setsid ros2 launch carehome_navigation navigation.launch.py \
  world:="$world" gui:="${GUI:-false}" rviz:="${RVIZ:-false}" \
  >"$log_dir/launch.log" 2>&1 &
launch_pid=$!

cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.1; done
  kill -TERM -- "-$launch_pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$launch_pid" 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

echo "Launch log: $log_dir/launch.log"
check="${CHECK:-navigate_to_room}"
status=0
ros2 run carehome_navigation "$check" --room "$room" | tee "$log_dir/result.jsonl" || status=$?
if [ "$status" -eq 0 ] && [ "$check" = navigate_to_room ]; then
  echo "PASS: Nav2 reached $room"
elif [ "$status" -eq 0 ]; then
  echo "PASS: $check ($room, world $world)"
else
  echo "FAIL: see $log_dir (last launch lines below)" >&2
  tail -n 40 "$log_dir/launch.log" >&2
fi
exit "$status"

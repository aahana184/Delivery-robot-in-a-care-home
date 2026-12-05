#!/usr/bin/env bash
# First Nav2 target: fresh SLAM + Nav2 drives the robot from the nurse station
# into one resident room. Run inside the sourced Dev Container from the repo root:
#   bash simulation/verify_navigation.sh            # Room 2, headless
#   ROOM=room_1 GUI=true bash simulation/verify_navigation.sh
#   ROBOT=turtlebot3_burger bash simulation/verify_navigation.sh   # the earlier robot
# CHECK selects the check script (default navigate_to_room), CHECK_ARGS adds its
# arguments and LAUNCH the launch file; see verify_blocked_door.sh and
# verify_delivery_blockage.sh.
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
# Sets the default robot for the launch files (robots.json otherwise). The trolley
# checks read the robot from the running simulation, so robot:= in LAUNCH_ARGS works too.
if [ -n "${ROBOT:-}" ]; then export CAREHOME_ROBOT="$ROBOT"; fi
# launch.log and result.jsonl go to a fresh folder under ros2_ws/log. With
# CAREHOME_LOG_DIR set (the paired runner sets it to the leg's folder) they go to
# "$CAREHOME_LOG_DIR/navigation-check" instead, so they stay with the run's other logs.
if [ -n "${CAREHOME_LOG_DIR:-}" ]; then
  log_dir="$CAREHOME_LOG_DIR/navigation-check"
  mkdir -p "$log_dir"
else
  log_dir="$(mktemp -d "$repo_dir/ros2_ws/log/navigation-check.XXXXXX")"
fi

# Force-stopped runs leave Fast DDS shared-memory segments behind; after a day of
# testing they filled the container's 64 MB /dev/shm and nodes could no longer
# discover each other. This removes only segments whose processes have exited.
fastdds shm clean >/dev/null 2>&1 || true

# Ask the network directly: the ros2 daemon caches nodes from a run that just
# ended and would report the domain as busy for a while.
ros2 daemon stop >/dev/null 2>&1 || true
if [ -n "$(timeout 8 ros2 node list --no-daemon --spin-time 2 2>/dev/null)" ]; then
  echo "ROS domain $ROS_DOMAIN_ID is busy; set CAREHOME_NAV_TEST_DOMAIN_ID to a free one." >&2
  exit 2
fi

# shellcheck disable=SC2086  # LAUNCH_ARGS is a deliberate word list
setsid ros2 launch carehome_navigation "${LAUNCH:-navigation.launch.py}" \
  world:="$world" gui:="${GUI:-false}" rviz:="${RVIZ:-false}" ${LAUNCH_ARGS:-} \
  >"$log_dir/launch.log" 2>&1 &
launch_pid=$!

cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.1; done
  kill -TERM -- "-$launch_pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$launch_pid" 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
  fastdds shm clean >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

echo "Launch log: $log_dir/launch.log"
check="${CHECK:-navigate_to_room}"
status=0
# shellcheck disable=SC2086  # CHECK_ARGS is a deliberate word list
if [ "$check" = paired_delivery_experiment ]; then
  python3 -m experiments.ros_pair --single | tee "$log_dir/result.jsonl" || status=$?
else
  ros2 run carehome_navigation "$check" --room "$room" ${CHECK_ARGS:-} | tee "$log_dir/result.jsonl" || status=$?
fi
if [ "$status" -eq 0 ] && [ "$check" = navigate_to_room ]; then
  echo "PASS: Nav2 reached $room"
elif [ "$status" -eq 0 ]; then
  echo "PASS: $check ($room, world $world)"
else
  echo "FAIL: see $log_dir (last launch lines below)" >&2
  tail -n 40 "$log_dir/launch.log" >&2
fi
exit "$status"

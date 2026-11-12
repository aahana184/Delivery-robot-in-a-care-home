#!/usr/bin/env bash
set -eo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

cd "$repo_dir"
python3 -m unittest discover -v
cd ros2_ws
colcon test --packages-select carehome_interfaces carehome_task_manager
colcon test-result --verbose

run_logs="$(mktemp -d "$repo_dir/ros2_ws/log/devcontainer-smoke.XXXXXX")"
launch_pid=""
group_alive() {
  kill -0 -- "-$launch_pid" 2>/dev/null
}
wait_for_group() {
  for _ in {1..50}; do
    if ! group_alive; then return 0; fi
    sleep 0.1
  done
  return 1
}
cleanup() {
  status=$?
  trap - EXIT INT TERM
  if [ -n "$launch_pid" ]; then
    # Let launch forward SIGINT once; signalling every node too interrupts cleanup twice.
    kill -INT "$launch_pid" 2>/dev/null || true
    if ! wait_for_group; then
      kill -TERM -- "-$launch_pid" 2>/dev/null || true
      if ! wait_for_group; then
        kill -KILL -- "-$launch_pid" 2>/dev/null || true
      fi
    fi
    wait "$launch_pid" 2>/dev/null || true
    if ! wait_for_group; then
      printf 'Mock process group did not stop: %s\n' "$launch_pid" >&2
      status=1
    fi
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid ros2 launch carehome_task_manager mock_delivery.launch.py > "$run_logs/launch.log" 2>&1 &
launch_pid=$!
if ! ros2 run carehome_task_manager mock_smoke_test | tee "$run_logs/smoke.json"; then
  cat "$run_logs/launch.log"
  exit 1
fi
printf 'Mock launch and smoke logs: %s\n' "$run_logs"

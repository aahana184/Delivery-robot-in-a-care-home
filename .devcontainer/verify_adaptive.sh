#!/usr/bin/env bash
set -eo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="${CAREHOME_ADAPTIVE_TEST_DOMAIN_ID:-82}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

cd "$repo_dir"
python3 - <<'CHECK'
import rclpy
import time
rclpy.init()
node = rclpy.create_node("adaptive_mock_domain_check")
try:
    deadline = time.monotonic()+2
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    if any(name != node.get_name() for name,_ in node.get_node_names_and_namespaces()):
        raise RuntimeError("adaptive test domain occupied; choose CAREHOME_ADAPTIVE_TEST_DOMAIN_ID")
finally:
    node.destroy_node()
    rclpy.shutdown()
CHECK

run_logs="$(mktemp -d "$repo_dir/ros2_ws/log/adaptive-smoke.XXXXXX")"
launch_pid=""
smoke_pid=""
wait_for_group() {
  for _ in {1..50}; do
    if ! kill -0 -- "-$1" 2>/dev/null; then return 0; fi
    sleep 0.1
  done
  return 1
}
cleanup() {
  status=$?
  trap - EXIT INT TERM
  for pid in "$smoke_pid" "$launch_pid"; do
    if [ -z "$pid" ]; then continue; fi
    kill -INT "$pid" 2>/dev/null || true
    if ! wait_for_group "$pid"; then
      kill -TERM -- "-$pid" 2>/dev/null || true
      if ! wait_for_group "$pid"; then kill -KILL -- "-$pid" 2>/dev/null || true; fi
    fi
    wait "$pid" 2>/dev/null || true
    if ! wait_for_group "$pid"; then
      printf 'Adaptive mock process group did not stop: %s\n' "$pid" >&2
      status=1
    fi
  done
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid ros2 launch carehome_task_manager adaptive_mock_delivery.launch.py > "$run_logs/launch.log" 2>&1 &
launch_pid=$!
setsid ros2 run carehome_task_manager adaptive_mock_smoke_test > "$run_logs/smoke.json" 2>&1 &
smoke_pid=$!
deadline=$((SECONDS+35))
while kill -0 "$smoke_pid" 2>/dev/null; do
  if ! kill -0 "$launch_pid" 2>/dev/null || [ "$SECONDS" -ge "$deadline" ]; then
    cat "$run_logs/launch.log" "$run_logs/smoke.json"
    printf 'Adaptive launch exited or test exceeded its time limit.\n' >&2
    exit 1
  fi
  sleep 0.1
done
if ! wait "$smoke_pid" || ! kill -0 "$launch_pid" 2>/dev/null; then
  cat "$run_logs/launch.log" "$run_logs/smoke.json"
  exit 1
fi
cat "$run_logs/smoke.json"
printf 'Adaptive launch and smoke logs: %s\n' "$run_logs"

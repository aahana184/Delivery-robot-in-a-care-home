#!/usr/bin/env bash
set -eo pipefail
export DISPLAY=:99

if [ "${1:-}" != "--serve" ]; then
  if curl -fsS http://localhost:6080/vnc.html >/dev/null 2>&1; then exit 0; fi
  repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
  mkdir -p "$repo_dir/ros2_ws/log"
  nohup bash "$repo_dir/.devcontainer/desktop.sh" --serve \
    > "$repo_dir/ros2_ws/log/desktop.log" 2>&1 < /dev/null &
  desktop_pid=$!
  for _ in {1..100}; do
    if curl -fsS http://localhost:6080/vnc.html >/dev/null 2>&1; then
      printf 'Gazebo desktop: http://localhost:6080/vnc.html\n'
      exit 0
    fi
    if ! kill -0 "$desktop_pid" 2>/dev/null; then break; fi
    sleep 0.1
  done
  cat "$repo_dir/ros2_ws/log/desktop.log"
  exit 1
fi

children=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${children[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
Xvfb :99 -screen 0 1280x800x24 -ac -nolisten tcp +extension GLX &
children+=("$!")
for _ in {1..100}; do
  if xdpyinfo -display :99 >/dev/null 2>&1; then break; fi
  sleep 0.1
done
xdpyinfo -display :99 >/dev/null
fluxbox -display :99 &
children+=("$!")
x11vnc -display :99 -forever -shared -nopw -localhost -rfbport 5900 -quiet &
children+=("$!")
websockify --web=/usr/share/novnc/ 0.0.0.0:6080 localhost:5900 &
children+=("$!")
wait "${children[-1]}"

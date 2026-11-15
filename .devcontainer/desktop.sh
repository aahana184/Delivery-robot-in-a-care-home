#!/usr/bin/env bash
set -eo pipefail
export DISPLAY=:99
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
health="$repo_dir/.devcontainer/desktop_health.py"

if [ "${1:-}" != "--serve" ]; then
  if python3 "$health" --quiet; then exit 0; fi
  mkdir -p "$repo_dir/ros2_ws/log"
  # nohup alone leaves children in the postStartCommand terminal's session.
  # x11vnc installs its own HUP handler, so detach the whole desktop session.
  nohup setsid bash "$repo_dir/.devcontainer/desktop.sh" --serve \
    > "$repo_dir/ros2_ws/log/desktop.log" 2>&1 < /dev/null &
  desktop_pid=$!
  for _ in {1..100}; do
    if python3 "$health" --quiet; then
      printf 'Gazebo desktop: http://localhost:6080/vnc.html\n'
      exit 0
    fi
    if ! kill -0 "$desktop_pid" 2>/dev/null; then break; fi
    sleep 0.1
  done
  kill -TERM "$desktop_pid" 2>/dev/null || true
  wait "$desktop_pid" 2>/dev/null || true
  cat "$repo_dir/ros2_ws/log/desktop.log"
  python3 "$health" || true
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
# A live static web page must never hide a dead VNC/X server.
status=0
wait -n "${children[@]}" || status=$?
printf 'Desktop service exited (status %s); stopping the desktop.\n' "$status" >&2
exit 1

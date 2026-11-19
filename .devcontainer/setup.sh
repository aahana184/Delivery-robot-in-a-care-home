#!/usr/bin/env bash
set -eo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$repo_dir/ros2_ws"
colcon build --symlink-install --packages-up-to carehome_task_manager carehome_simulation carehome_navigation

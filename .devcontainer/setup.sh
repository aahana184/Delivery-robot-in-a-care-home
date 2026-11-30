#!/usr/bin/env bash
set -eo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$repo_dir/ros2_ws"
slam_source_dir="$(python3 "$repo_dir/.devcontainer/prepare_slam.py")"
if ! rosdep check --from-paths src "$slam_source_dir" --ignore-src --rosdistro jazzy \
    --dependency-types build --dependency-types buildtool --dependency-types exec >/dev/null 2>&1; then
  sudo apt-get update
  rosdep install --from-paths src "$slam_source_dir" --ignore-src --rosdistro jazzy \
    --dependency-types build --dependency-types buildtool --dependency-types exec -y
fi
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src "$slam_source_dir" \
  --allow-overriding slam_toolbox --executor sequential --symlink-install \
  --packages-up-to carehome_task_manager carehome_simulation carehome_navigation \
  --cmake-args -DBUILD_TESTING=ON

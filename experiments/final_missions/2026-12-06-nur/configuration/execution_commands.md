# Environment commands used

The tag was fetched with `git fetch origin tag experiments-final`. A detached worktree was created with:

```bash
git worktree add --detach /private/tmp/carehome-final-experiments-20261206/frozen experiments-final
```

The documented image build ran from that worktree:

```bash
docker build -f .devcontainer/Dockerfile -t carehome-dev:local .
```

The container invocation used these exact collection paths and overrides. Its full resolved configuration is also in `docker-container.json`.

```bash
docker run -d --init --name carehome-final-20261206 --memory=6g --cpus=6 \
  -v /private/tmp/carehome-final-experiments-20261206/frozen:/workspaces/Robot-carehome:ro \
  -v /Users/nurmuhdnazmi/Documents/uni/Robot-carehome/.git:/Users/nurmuhdnazmi/Documents/uni/Robot-carehome/.git:ro \
  -v /private/tmp/carehome-final-experiments-20261206/evidence:/evidence \
  -v /private/tmp/carehome-final-experiments-20261206/evidence/environment/build:/workspaces/Robot-carehome/ros2_ws/build \
  -v /private/tmp/carehome-final-experiments-20261206/evidence/environment/install:/workspaces/Robot-carehome/ros2_ws/install \
  -v /private/tmp/carehome-final-experiments-20261206/evidence/environment/log:/workspaces/Robot-carehome/ros2_ws/log \
  -p 127.0.0.1:6080:6080 -e ROS_DOMAIN_ID=87 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e DISPLAY=:99 -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb \
  -e ROS_LOG_DIR=/evidence/environment/log/ros carehome-dev:local sleep infinity
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
cd /workspaces/Robot-carehome/ros2_ws
slam_src="$(python3 ../.devcontainer/prepare_slam.py)"
sudo apt-get update -qq
rosdep update --rosdistro jazzy
rosdep install --from-paths src "$slam_src" --ignore-src --rosdistro jazzy \
  --dependency-types build --dependency-types buildtool --dependency-types exec -y
sudo apt-get install -y --no-install-recommends ffmpeg
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src "$slam_src" \
  --executor sequential --symlink-install \
  --packages-up-to carehome_task_manager carehome_simulation carehome_navigation \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
cd ..
bash .devcontainer/desktop.sh
```

No regression suite was run or source fix made. The same environment was reused. Each run used the sourced workspace and `python3 /evidence/orchestration/start_run.py mission_0N`; the exact per-process commands, IDs, timestamps and partition are in its manifest. `finish_run.py` waited for the frozen mission's terminal outcome, requested safe stop, verified quiescence and finalised the bag/video before analysis and packaging. The five official IDs must not be overwritten or repeated.

Final archive paths may differ from these original collection paths; see provenance.md. For a separate reproduction, bind the archived canonical source/build/evidence locations to the same container workspace paths and use a new diagnostic output directory and partition.

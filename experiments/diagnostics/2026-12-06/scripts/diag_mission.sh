#!/usr/bin/env bash
# Scratch diagnostic for the 6 Dec failures: one full custom-robot mission on the frozen tag.
#   light: rviz:=false, no bag (our earlier 6/6 conditions)
#   heavy: rviz:=true on a software-rendered virtual display + Nur's 30-topic MCAP bag
# Both runs use the same scripted operator labels, the same snapshot recorder and diag_probe.py.
mode=${1:?light or heavy}; limit=${2:-1800}
cd /workspaces/Robot-carehome
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
export ROS_LOG_DIR=/workspaces/Robot-carehome/ros2_ws/log/ros ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="diag-$mode-$$"
robot=carehome_delivery_robot
here=$(cd "$(dirname "$0")" && pwd)
out=ros2_ws/log/diagnostics/diag-$mode-$(date +%H%M%S); mkdir -p $out
labels=$PWD/$out/manual-destinations.json
echo "### diag $mode revision $(git rev-parse --short HEAD) dirty=$(git status --porcelain -- ros2_ws/src | wc -l) out $out"
fastdds shm clean >/dev/null 2>&1; ros2 daemon stop >/dev/null 2>&1
rviz=false
if [ "$mode" = heavy ]; then
  rviz=true
  export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 QT_QPA_PLATFORM=xcb
  pgrep -x Xvfb >/dev/null || { setsid Xvfb :99 -screen 0 1280x800x24 -ac -nolisten tcp +extension GLX >$out/xvfb.log 2>&1 & sleep 2; }
fi
setsid ros2 launch carehome_navigation mission.launch.py robot:=$robot world:=care_home rviz:=$rviz gui:=false \
  policy_mode:=adaptive destinations_file:=$labels > $out/launch.log 2>&1 &
pid=$!
python3 $here/diag_probe.py $out/probe.jsonl $limit > $out/probe.log 2>&1 &
probe=$!
python3 $here/e2e_snap.py $out/snaps $limit > $out/snap.log 2>&1 &
snap=$!
bag=
if [ "$mode" = heavy ]; then
  sleep 3
  ros2 bag record --use-sim-time --include-hidden-topics --storage mcap -o $out/bag /clock /scan /odom /tf /tf_static /pose /map \
    /mission/events /mission/state /mission/tf_ownership /mission/path_validation /mission/validated_path /mission/preflight_path \
    /mission/transition_state /transition_controller/events /plan /received_global_plan /navigate_to_pose/_action/status \
    /navigate_to_pose/_action/feedback /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /delivery/requests \
    /delivery/events /delivery/status /delivery/ownership /delivery/blockage /goal_pose /simulation/ground_truth > $out/bag.log 2>&1 &
  bag=$!
  # Disk guard: stop the bag if the Mac disk drops below 700 MB free.
  ( while kill -0 $bag 2>/dev/null; do
      free=$(df -Pm /workspaces/Robot-carehome | awk 'NR==2{print $4}')
      if [ "$free" -lt 700 ]; then echo "disk guard: ${free} MB free, stopping bag" >> $out/bag.log; kill -INT $bag; fi
      sleep 10
    done ) &
fi
python3 $here/e2e_operator.py $labels $robot 90 > $out/operator.log 2>&1 &
op=$!
ros2 run carehome_task_manager request_sender --ros-args -p scenario:=s1 -p use_sim_time:=true -p exit_when_done:=true > $out/sender.log 2>&1 &
snd=$!
python3 $here/e2e_watch.py $limit 2>&1 | tee $out/watch.log | cut -c1-400
grep operator $out/operator.log
kill $op $snd 2>/dev/null; sleep 2
[ -n "$bag" ] && kill -INT $bag 2>/dev/null
kill -INT $snap $probe 2>/dev/null
ros2 service call /mission/stop std_srvs/srv/Trigger '{}' >/dev/null 2>&1 &
sleep 8
kill -INT $pid 2>/dev/null; sleep 6; kill -TERM -- -$pid 2>/dev/null; sleep 1; kill -KILL -- -$pid 2>/dev/null
ros2 daemon stop >/dev/null 2>&1; fastdds shm clean >/dev/null 2>&1
echo "--- summary"
grep -c "Goal succeeded" $out/launch.log | sed 's/^/nav2 goals succeeded: /'
grep -c "Goal failed" $out/launch.log | sed 's/^/nav2 goals failed: /'
grep -c -E "Traceback" $out/launch.log | sed 's/^/tracebacks: /'
grep -m3 -E "health|clock unavailable|future-dated|readiness changed" $out/launch.log | cut -c1-300
du -sh $out

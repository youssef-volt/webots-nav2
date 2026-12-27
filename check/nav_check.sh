#!/usr/bin/env bash
# The navigation run, as the CI job does it.
#
#   bash check/nav_check.sh [goal_x goal_y]
#
# Brings up the arena, the drive and Nav2, sends one NavigateToPose goal and exits with the goal
# client's status: 0 only when the action came back SUCCEEDED and the robot stopped within the
# tolerance of the goal. Everything the run said is left in /tmp/nav.log.
# No `set -u`: the ROS setup scripts read variables they do not set, and a shell that exits on an
# unbound variable exits before it has printed anything to say why.
set -o pipefail
goal_x="${1:-0.0}"
goal_y="${2:-2.2}"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export WEBOTS_HOME=/usr/local/webots LIBGL_ALWAYS_SOFTWARE=1

ros2 launch wnav_bringup nav.launch.py > /tmp/nav.log 2>&1 &
launch_pid=$!

# The action server only exists once bt_navigator has activated, which is after Webots has come up.
for i in $(seq 1 300); do
  if ros2 action list 2>/dev/null | grep -qx '/navigate_to_pose'; then
    echo "navigate_to_pose appeared after ${i}s"
    break
  fi
  sleep 1
done

ros2 run wnav_goal goal_client --ros-args -p use_sim_time:=true \
  -p goal_x:="$goal_x" -p goal_y:="$goal_y" -p tolerance_m:=0.35 -p timeout_s:=240.0
rc=$?

# Only the launch is signalled, and by pid: a pattern-based kill here also matches this script's own
# command line, and a process-group kill takes the shell with it.
kill -INT "$launch_pid" 2>/dev/null || true
sleep 3
exit "$rc"

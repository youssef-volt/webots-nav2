#!/usr/bin/env bash
# The navigation run, as the CI job does it.
#
#   bash check/nav_check.sh [goal_x goal_y]
#
# Brings up the arena, the drive and Nav2, waits for the three things that have to be true before a
# goal means anything - the simulator publishing odometry, the lifecycle nodes active, and a
# map -> base_link transform - then sends one NavigateToPose goal. Exits with the goal client's
# status: 0 only when the action came back SUCCEEDED and the robot stopped within the tolerance.
# Everything the run said is left in /tmp/nav.log.
#
# The waits are the point. The first version of this script asked whether the navigate_to_pose
# action existed and sent the goal two seconds after launch: the action server exists while the
# node is still inactive, so the goal was rejected and the run failed for a reason that had nothing
# to do with navigation.
set -o pipefail
goal_x="${1:-0.0}"
goal_y="${2:-2.2}"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export WEBOTS_HOME=/usr/local/webots LIBGL_ALWAYS_SOFTWARE=1

ros2 launch wnav_bringup nav.launch.py > /tmp/nav.log 2>&1 &
launch_pid=$!

stop() {
  kill -INT "$launch_pid" 2>/dev/null || true
  sleep 3
  exit "$1"
}

# 1. The simulation is running and the driver is publishing. Webots under software rendering takes
#    between ten seconds and a few minutes to get here.
echo "waiting for /odom"
for i in $(seq 1 300); do
  if timeout 5 ros2 topic echo /odom --once > /dev/null 2>&1; then
    echo "odom after ${i}s"
    break
  fi
  sleep 1
  if [ "$i" = 300 ]; then echo "FAIL: no /odom in 300 s"; stop 10; fi
done

# 2. The lifecycle nodes are active. An inactive node still owns its action server, which is why
#    asking for the action is not the same question as asking whether the stack is up.
echo "waiting for the navigation stack"
for i in $(seq 1 150); do
  active=0
  for n in bt_navigator controller_server planner_server amcl map_server; do
    state=$(timeout 5 ros2 lifecycle get "/$n" 2>/dev/null | head -1)
    case "$state" in
      active*) active=$((active + 1)) ;;
    esac
  done
  if [ "$active" = 5 ]; then
    echo "all five lifecycle nodes active after $((i * 2))s"
    break
  fi
  sleep 2
  if [ "$i" = 150 ]; then
    echo "FAIL: only $active of 5 lifecycle nodes became active in 300 s"
    for n in bt_navigator controller_server planner_server amcl map_server; do
      echo "  $n: $(timeout 5 ros2 lifecycle get "/$n" 2>&1 | head -1)"
    done
    stop 11
  fi
done

# 3. The frame chain. amcl publishes map -> odom only once it has a scan, a pose and the odometry
#    transform, so this is the question that decides whether a goal can be planned at all.
echo "waiting for map -> base_link"
for i in $(seq 1 120); do
  if timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q Translation; then
    echo "map -> base_link after ${i}s"
    break
  fi
  sleep 1
  if [ "$i" = 120 ]; then echo "FAIL: no map -> base_link transform in 120 s"; stop 12; fi
done

ros2 run wnav_goal goal_client --ros-args -p use_sim_time:=true \
  -p goal_x:="$goal_x" -p goal_y:="$goal_y" -p tolerance_m:=0.35 -p timeout_s:=240.0
rc=$?
stop "$rc"

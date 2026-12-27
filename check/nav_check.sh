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
# Every wait has a budget and says what it is waiting for while it waits. The whole script is
# bounded at about twelve minutes: the first version had waits that added up to sixteen, so a stuck
# wait was killed by the step's own timeout and printed nothing at all.
goal_x="${1:-0.0}"
goal_y="${2:-2.2}"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
export WEBOTS_HOME=/usr/local/webots LIBGL_ALWAYS_SOFTWARE=1

# The robot first, the navigation stack after. Starting both in one second starves Webots while it
# loads the world on a two-core runner, and the driver's controller gives up before the robot is
# listed - twelve restarts and no simulation.
echo "simulators already running:"
ps -eo pid,comm,args | grep -iE 'webots' | grep -v grep | head -10 || true
echo "port 1234:"; (ss -ltn 2>/dev/null || netstat -ltn 2>/dev/null) | grep 1234 || echo "  nothing listening"

ros2 launch wnav_bringup sim.launch.py > /tmp/nav.log 2>&1 &
launch_pid=$!
nav2_pid=""

stop() {
  echo "== the navigation launch said"
  tail -30 /tmp/nav2.log 2>/dev/null
  echo "== last 40 lines of /tmp/nav.log"
  tail -40 /tmp/nav.log
  echo "== what the driver said"
  grep -E '\[wnav\]:' /tmp/nav.log | tail -12
  # SIGTERM to the two launches by pid, not a pattern and not a process group. Without it the step
  # does not end: run 52089150497 reached the goal in four minutes, printed status 4, and then sat
  # until the step's eighteen-minute timeout because a process still held the pipe the step writes
  # to. SIGTERM is not caught by ros2 launch the way SIGINT is, so it does not walk back up here.
  kill -TERM "$nav2_pid" "$launch_pid" 2>/dev/null
  sleep 2
  exit "$1"
}

# A Webots left over from an earlier step holds the IPC port, and this run's simulator then cannot
# start: its controller crash-loops against the old socket while the old instance keeps publishing
# /odom, so the check sees odometry from a simulation it did not start.
# Three processes make up a running simulation and all three have to go before the next one starts:
# `webots` is a shell wrapper that execs `webots-bin`, and the controller is `driver` (it runs
# /opt/ros/jazzy/lib/webots_ros2_driver/driver). A surviving `driver` still holds the robot over the
# IPC socket, so a new simulator starts, cannot attach, and its controller restarts in a loop while
# /odom keeps arriving from the step before. All three are matched by exact process name: a -f
# pattern matches the script that runs it.
alive() {
  pgrep -x driver > /dev/null || pgrep -x webots-bin > /dev/null || pgrep -x webots > /dev/null
}

stop_sim() {
  for sig in TERM KILL; do
    for name in driver webots-bin webots; do
      pgrep -x "$name" | xargs -r kill -"$sig" 2>/dev/null || true
    done
    for i in $(seq 1 20); do
      alive || return 0
      sleep 0.5
    done
    echo "the earlier simulation survived SIG${sig}"
  done
  return 1
}

if alive; then
  echo "a simulation from an earlier step is still running; stopping it"
  if ! stop_sim; then
    echo "FAIL: a simulation from an earlier step cannot be stopped, so anything this check"
    echo "      measures afterwards would be that simulation's, not its own"
    exit 14
  fi
  echo "the earlier simulation is gone"
fi

# $1 label, $2 budget in seconds, $3 command that succeeds when the thing is true
wait_for() {
  local label="$1" budget="$2" probe="$3" i=0
  echo "waiting for $label (up to ${budget}s)"
  while [ "$i" -lt "$budget" ]; do
    if eval "$probe" > /dev/null 2>&1; then
      echo "$label after ${i}s"
      return 0
    fi
    sleep 5
    i=$((i + 5))
    if [ $((i % 30)) -eq 0 ]; then
      echo "  still waiting for $label at ${i}s: $(tail -1 /tmp/nav.log)"
    fi
  done
  echo "FAIL: $label did not happen within ${budget}s"
  return 1
}

wait_for "/odom to be published" 240 "timeout 5 ros2 topic echo /odom --once" || stop 10

# A controller that keeps dying and being respawned means the simulator is gone: the extern
# controller cannot attach to a world that is not there, retries for fifty seconds and exits 1.
# Saying that plainly beats waiting three minutes for lifecycle nodes that will never activate.
restarts=$(grep -c 'webots_controller_wnav.*process started' /tmp/nav.log)
echo "the Webots controller has started $restarts time(s)"
if [ "$restarts" -gt 2 ]; then
  echo "FAIL: the Webots controller is restarting, so the simulation is not staying up"
  echo "driver processes: $(pgrep -x driver | wc -l), webots: $(pgrep -x webots-bin | wc -l)"
  echo "processes now:"
  ps -eo pid,comm,args | grep -iE 'webots' | grep -v grep | head -10 || true
  grep -inE "error|died|failure|exception|segmentation|abort|retrying" /tmp/nav.log | head -20
  stop 13
fi

echo "starting the navigation stack"
# Its own file, because the simulator's log is long and a launch that dies at startup would be at
# the top of a file nobody prints. This is printed whenever the check gives up.
ros2 launch wnav_bringup nav2.launch.py > /tmp/nav2.log 2>&1 &
nav2_pid=$!

all_active() {
  for n in bt_navigator controller_server planner_server smoother_server behavior_server \
           waypoint_follower velocity_smoother collision_monitor amcl map_server; do
    state=$(timeout 5 ros2 lifecycle get "/$n" 2>/dev/null | head -1)
    case "$state" in
      active*) ;;
      *) return 1 ;;
    esac
  done
  return 0
}

wait_for "the ten lifecycle nodes to be active" 180 "all_active" || {
  for n in bt_navigator controller_server planner_server smoother_server behavior_server \
           waypoint_follower velocity_smoother collision_monitor amcl map_server; do
    echo "  $n: $(timeout 5 ros2 lifecycle get "/$n" 2>&1 | head -1)"
  done
  stop 11
}

# tf2_echo has to be told to use the simulation's clock. Without it the tool looks up the transform
# at wall-clock time (about 1.8e9 s) in a cache that holds simulation time (a few seconds), fails,
# and reports no transform while the transform is there.
pose_of() {
  timeout 8 ros2 topic echo "$1" --once 2>/dev/null | grep -A3 'position:' | tr '\n' ' ' | tr -s ' '
}

# The question is whether amcl broadcasts in the map frame at all. tf2_echo asks for the transform
# at "now", and against a simulation whose TF lags by a few milliseconds that lookup fails while the
# transform is being published every step - the check has been answering a harder question than the
# one that matters and calling the answer no.
echo "waiting for the map frame (up to 120s)"
i=0
while [ "$i" -lt 120 ]; do
  timeout 6 ros2 topic echo /tf > /tmp/tf.txt 2>/dev/null
  if grep -q 'frame_id: map' /tmp/tf.txt; then
    echo "the map frame after ${i}s"
    break
  fi
  sleep 5
  i=$((i + 5))
  if [ $((i % 30)) -eq 0 ]; then
    echo "  at ${i}s: odom $(pose_of /odom)"
    echo "  at ${i}s: amcl $(pose_of /amcl_pose)"
  fi
done
if [ "$i" -ge 120 ]; then
  echo "FAIL: nothing broadcast in the map frame in 120 s, so amcl is not publishing map -> odom"
  echo "  odom $(pose_of /odom)"
  echo "  amcl $(pose_of /amcl_pose)"
  stop 12
fi

# Who publishes the command the robot obeys, and with what QoS. The driver received zero commands
# in run 52077884805 while the controller reported no progress; this says which link in the chain
# is missing rather than which one is suspected.
echo "== /cmd_vel publishers"
timeout 10 ros2 topic info /cmd_vel -v 2>&1 | grep -E "Type:|Publisher count|Subscription count|Node name|Reliability|Durability" | head -24

ros2 run wnav_goal goal_client --ros-args -p use_sim_time:=true \
  -p goal_x:="$goal_x" -p goal_y:="$goal_y" -p tolerance_m:=0.35 -p timeout_s:=240.0 &
goal_pid=$!

# Which link in the command chain carries anything while the goal is being driven. Nav2's chain is
# controller_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor ->
# /cmd_vel, and a rate of zero at one of them says where it stops. The driver reported zero
# commands while the controller reported no progress, and no log line said which link was silent.
for t in /cmd_vel_nav /cmd_vel_smoothed; do
  echo "== the rate on $t"
  timeout 10 ros2 topic hz "$t" 2>&1 | grep -E "average rate" | head -2
done

# /cmd_vel carries two types, so "the rate on /cmd_vel" is not one question. Ask for a message of
# each type by name: whichever answers is what is actually being published, and whichever does not
# is what the driver is listening for.
for t in geometry_msgs/msg/TwistStamped geometry_msgs/msg/Twist; do
  echo "== one $t message on /cmd_vel"
  timeout 12 ros2 topic echo /cmd_vel "$t" --once 2>&1 | head -4
done

wait "$goal_pid"
rc=$?
stop "$rc"

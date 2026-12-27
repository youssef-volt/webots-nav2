# webots-nav2

[![slice](https://github.com/youssef-volt/webots-nav2/actions/workflows/slice.yml/badge.svg)](https://github.com/youssef-volt/webots-nav2/actions/workflows/slice.yml)
[![licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)

A differential-drive robot in Webots that plans a path around obstacles with Nav2 and drives it,
with a goal client that reports the pose error it actually finished with. ROS 2 Jazzy, C++ nodes,
colcon, ament. The whole thing runs headless in CI, and the badge above is the proof: every push
builds the workspace, starts the simulator under a virtual display, commands the robot forward,
sends a navigation goal, and fails if the robot does not arrive.

This is one slice of a four-part ROS 2 series, not a framework. The slice is navigation: a map, a
planner, a controller, a localizer, and a robot that gets driven to a goal.

## Which simulator, and why

The series uses two simulators, on purpose, and each README says which one it uses and why:

| repo | simulator | why |
| --- | --- | --- |
| [gazebo-diff-drive](https://github.com/youssef-volt/gazebo-diff-drive) | Gazebo Sim | a full 3D scene to photograph, with the physics of a real vehicle model |
| **webots-nav2** (this repo) | Webots | it produces a real `/scan` from a real lidar with no GPU |
| [diff-drive-control](https://github.com/youssef-volt/diff-drive-control) | Gazebo Sim | ros2_control against a simulated hardware interface |
| [arm6-moveit](https://github.com/youssef-volt/arm6-moveit) | Gazebo Sim | MoveIt 2 against a six-axis arm |

The reason is evidence, not preference. In Gazebo Sim the sensor pipeline needs a GL context that a
headless runner does not have: at `-v 4` the sensors system starts its render thread and then sits
in `Sensors.cc Waiting for init` for the whole run, while a camera on the same link publishes
nothing. That is recorded in the `lidar-probe` branch of `gazebo-diff-drive` with three run ids.
Webots' lidar is computed without that path, so the scan is a real published `LaserScan` that Nav2
consumes, and the navigation run in this repo is real: the planner sees the pillar, the controller
drives the robot around it, and the goal client measures where the robot stopped.

## The robot

`src/wnav_bringup/worlds/arena.wbt` is a 6 x 6 m arena with four walls and two pillars, and a robot
with two driven wheels, a caster and a lidar.

| what | value | where it comes from |
| --- | --- | --- |
| wheel radius | 0.033 m | the wheel geometry in the world |
| track (wheel centre to centre) | 0.18 m | the hinge anchors in the world |
| motor ceiling | 6.28 rad/s | the `RotationalMotor` in the world, which is 0.207 m/s here |
| chassis | 0.18 x 0.16 x 0.11 m, 1.2 kg | the box the robot is built from |
| chassis radius for the costmaps | 0.12 m | the circumscribed radius of that box |
| lidar | 360 beams, 2π, 0.12 to 3.5 m | the `Lidar` node in the world |
| start pose | (-2, -2), heading +x | the robot's `translation` in the world |

The fastest this robot can go is 0.207 m/s, and every speed in `config/nav2_params.yaml` is at or
under it. A controller allowed 0.5 m/s would ask for a speed the wheels cannot reach and then report
a progress failure, which reads like a navigation bug and is really an unreachable parameter.

## The packages

| package | language | what it is |
| --- | --- | --- |
| `wnav_driver` | C++ | the Webots plugin: reads the wheel encoders, publishes `/odom` and `/scan`, subscribes `/cmd_vel` |
| `wnav_bringup` | C++ + launch | the world, the robot description, the map, the Nav2 parameters, the launch files |
| `wnav_goal` | C++ | a `NavigateToPose` action client that prints the final error and exits non-zero outside tolerance |

`wnav_driver` is a `webots_ros2_driver` plugin, not a separate node: it runs inside Webots' own
controller process and gets a `step()` callback every simulation step. The odometry is the robot's
own estimate - wheel angles integrated by midpoint arcs - and not the simulator's ground truth,
which is the difference between a driver and a cheat.

The arithmetic that can be wrong lives in `include/wnav_driver/DifferentialDrive.hpp`, which has no
ROS and no Webots in it, so `test_differential_drive` can check it in a millisecond: equal arcs go
straight, opposite arcs turn in place, a full turn returns to the origin, doubling the track halves
the turn, and the wheels are clamped at the motor's ceiling.

## The map is generated from the world

`src/wnav_bringup/maps/arena.pgm` is not drawn by hand. `maps/make_map.py` reads every top-level
`Solid` in `arena.wbt` and its `boundingObject`, and rasterises it at 0.05 m per cell:

```bash
python3 src/wnav_bringup/maps/make_map.py           # writes arena.pgm and arena.yaml
python3 src/wnav_bringup/maps/make_map.py --check   # fails if the committed map is stale
```

A map and a world drift apart silently, and the failure looks like a navigation bug: a plan that
goes straight through a pillar the map does not have. The earlier hand-made map in this repo had the
walls and no pillars, which is exactly that bug, and the generator is what fixed it.

## Build

ROS 2 Jazzy, on Ubuntu 24.04. Webots comes from Cyberbotics' apt repository, and the ROS interface
from the ROS repository:

```bash
# Webots, from Cyberbotics
curl -fsSL https://cyberbotics.com/Cyberbotics.asc | sudo gpg --dearmor -o /usr/share/keyrings/cyberbotics.gpg
echo "deb [signed-by=/usr/share/keyrings/cyberbotics.gpg] http://cyberbotics.com/debian/ binary-amd64/" \
  | sudo tee /etc/apt/sources.list.d/cyberbotics.list
sudo apt-get update
sudo apt-get install -y webots ros-jazzy-webots-ros2 ros-jazzy-webots-ros2-driver \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup xvfb

mkdir -p ~/wnav_ws/src && cd ~/wnav_ws/src
git clone https://github.com/youssef-volt/webots-nav2.git
cd .. && source /opt/ros/jazzy/setup.bash
export WEBOTS_HOME=/usr/local/webots
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test && colcon test-result --verbose
```

`Dockerfile` does the same thing in one image, if you would rather not install anything:

```bash
docker build -t wnav .
docker run --rm wnav                            # the drive check
docker run --rm wnav bash check/nav_check.sh     # the navigation run
```

## Run

```bash
source install/setup.bash
export WEBOTS_HOME=/usr/local/webots

# the arena, the robot and the drive, with no navigation
ros2 launch wnav_bringup sim.launch.py

# the arena, the drive and Nav2, with the goal left to you
ros2 launch wnav_bringup nav.launch.py

# or send the goal this repo ships with
ros2 run wnav_goal goal_client --ros-args -p use_sim_time:=true -p goal_x:=0.0 -p goal_y:=2.2
```

On a machine with a display, Webots opens its own window. On a headless one it needs a virtual
display - `xvfb-run -a -s "-screen 0 1280x800x24" ros2 launch ...` - because Webots is a Qt
application and will not start without one. That is a display requirement, not a GPU requirement:
`LIBGL_ALWAYS_SOFTWARE=1` and Mesa's llvmpipe are enough.

## What the checks prove

`check/drive_check.py` and `check/nav_check.sh` are the two checks CI runs, and both fail the run.

**The drive check.** Waits for `/odom` and `/scan`, requires 360 lidar ranges inside the scan's own
declared limits, commands 0.15 m/s for three seconds, and fails unless the odometry shows at least
0.20 m of path with yaw inside 0.15 rad. It is deliberately not a set of `ros2 topic echo` calls
with `|| true` after them: the first version of this job was exactly that, and it reported a green
run in which both `/scan` and `/odom` had printed "does not appear to be published yet". A check
that cannot fail is worse than no check.

**The navigation run.** Brings up the arena, the drive and Nav2, waits for the `navigate_to_pose`
action server, sends one goal at (0.0, 2.2) and requires the action to come back `SUCCEEDED` with
the robot within 0.35 m of the goal. The goal is on the far side of the pillar at (0, 1) from the
start at (-2, -2): the straight line passes 0.52 m from the pillar's centre, 0.22 m from its
surface, so a robot of radius 0.12 has 0.10 m of clearance on that line. The planner has to bend
around the pillar, and the goal client prints the plan's length against the straight line so the
report says whether it did.

**The unit tests.** `test_differential_drive` is the odometry arithmetic; `test_plugin_loads` asks
pluginlib to construct the driver by the name the world uses, which is the same question the
simulator will ask. That second test is two milliseconds and it is what found both a missing rpath
and a missing plugin export, each of which had been a silent no-op in the world.

## What a green run measures

The numbers below are from run 52091614934 at head 43a6090, the last commit to change anything the
run exercises. Successive runs do not repeat them to the digit: across the seven green runs up to
head 25e8d9c, the drive path was 0.204 to 0.218 m and the distance from the goal where the robot
came to rest was 0.237 to 0.330 m.

The stop distance moves because it is not a fixed number to begin with. Nav2's goal checker accepts
the goal at `xy_goal_tolerance: 0.25` m, and the robot is still rolling when it does, so it comes to
rest anywhere from just inside 0.25 m to a few centimetres past it. `check/nav_check.sh` accepts up
to 0.35 m, and the worst of those runs, 0.330 m, left 20 mm of it.

Drive, from `check/drive_check.py`:

```
RESULT rest_path_m=0.0000 odom_messages=260 scan_ranges=360 scan_finite=360 scan_min=1.006
       scan_max=3.500 path_m=0.2183 x_m=0.2183 yaw_rad=0.0000 commanded=0.150 m/s
       for 2.53 s of simulation time
```

Navigation, from `wnav_goal`:

```
RESULT status=4 final_x=-0.251 final_y=2.054 error_m=0.290 tolerance_m=0.350
       plan_length_m=4.888 straight_line_m=4.652
```

Read together: the robot is still to within 0.0000 m before anything is commanded; its lidar sees
all 360 beams between 1.006 and 3.500 m; a 0.15 m/s command moves it 0.2183 m with no yaw drift;
and Nav2 then plans a 4.888 m route to a goal 4.652 m away in a straight line and drives it,
stopping 0.290 m from the goal. The plan is 0.236 m longer than the straight line because it goes
round the pillar at (0, 1) rather than through it.

## Limits

These are the things this repo does not do or cannot promise, written down rather than left in a log.

- **Webots version warning.** Cyberbotics' apt repository ships Webots R2027a, and
  `ros-jazzy-webots-ros2` carries libController R2025a, so Webots warns at every start that the
  versions differ. The C controller API used here is stable across those two releases and the drive
  and navigation runs are the evidence that it behaves, but the warning is real and this repo does
  not hide it.
- **No ros2_control.** The motors are driven directly through the Webots C API. `diff-drive-control`
  is the repo that puts a `ros2_control` hardware interface in front of a simulated robot; doing it
  here as well would be the same slice twice.
- **The map is static and the arena is known.** AMCL is given the start pose the world uses, because
  a localization that has to be driven around to converge is not something a check can rely on. A
  robot that starts somewhere else needs `initial_pose` changed, or a `/initialpose` message.
- **One goal, one shape.** The check drives to one goal in an empty arena with two pillars. It is
  evidence that planning, control, localization and the drive agree; it is not evidence about
  dynamic obstacles, narrow passages, or recovery behaviour, none of which are exercised.
- **Real time.** The simulation runs at real time under software rendering, so a 4.6 m path at
  0.18 m/s takes about half a minute. Nothing here is tuned for speed.
- **The controller is not tuned.** The MPPI critics and weights are Nav2's reference values, with
  only the velocity and acceleration limits changed to this robot's. They work here; they are not
  the result of a tuning study.
- **Python.** The robot, the driver, the goal client and the tests are C++. The launch files are
  Python because that is ROS 2's launch system, and `check/` and `maps/make_map.py` are Python
  because they are test harness and tooling, not the robot.

## Licence

MIT. See [LICENSE](LICENSE).

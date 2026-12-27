"""The arena, the robot and the drive, with no navigation.

The driver publishes the whole frame chain it owns: odom -> base_link from the wheel angles, and
base_link -> lidar_link as a static transform from the lidar's mount. There is no
robot_state_publisher here, because there is no joint to state - the robot is two wheels and a
fixed lidar - and a second node publishing the same frames is one more thing that has to be up
before Nav2 can see a scan.

    ros2 launch wnav_bringup sim.launch.py                 # realtime, no window
    ros2 launch wnav_bringup sim.launch.py mode:=fast      # as fast as the machine allows

The simulator runs headless here: Webots is a Qt application and will not start without a display,
so under CI it is started inside `xvfb-run`. That is a virtual display, not a GPU.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    share = get_package_share_directory("wnav_bringup")
    mode = LaunchConfiguration("mode")
    # The IPC port the controller and the simulator meet on. It is an argument so a second
    # simulation - a check that runs after another one - cannot land on a port a surviving process
    # still holds, which looks like a controller that will not attach and a robot that is missing.
    port = LaunchConfiguration("port")
    world = LaunchConfiguration("world")

    # No ros2_supervisor. That option injects a second Robot into the world whose controller
    # publishes /clock; if that controller does not come up, Webots waits for it before every step
    # and the whole simulation stands still while every other node looks healthy. The driver
    # publishes /clock itself from the simulator's own time, so there is one clock and one owner.
    webots = WebotsLauncher(
        world=os.path.join(share, "worlds", "arena.wbt"),
        mode=mode,
        port=port,
    )

    robot = WebotsController(
        robot_name="wnav",
        port=port,
        parameters=[{
            "robot_description": os.path.join(share, "resource", "wnav_robot.urdf"),
            # The driver reads time from Webots directly and stamps with it; it must not also try
            # to follow the /clock it publishes.
            "use_sim_time": False,
        }],
        respawn=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="realtime",
                              description="Webots startup mode"),
        DeclareLaunchArgument("port", default_value="1234",
                              description="Webots IPC port"),
        webots, robot,
    ])

"""The arena, the robot and the drive, with no navigation.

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
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    share = get_package_share_directory("wnav_bringup")
    mode = LaunchConfiguration("mode")
    world = LaunchConfiguration("world")

    # No ros2_supervisor. That option injects a second Robot into the world whose controller
    # publishes /clock; if that controller does not come up, Webots waits for it before every step
    # and the whole simulation stands still while every other node looks healthy. The driver
    # publishes /clock itself from the simulator's own time, so there is one clock and one owner.
    webots = WebotsLauncher(
        world=os.path.join(share, "worlds", "arena.wbt"),
        mode=mode,
    )

    # The driver pushes the real robot description into this node (set_robot_state_publisher below),
    # so it starts with a placeholder. Without a robot_state_publisher there is no base_link ->
    # lidar_link transform, the scan arrives in a frame nothing can transform from, and Nav2 sees a
    # lidar that reports nothing - which looks like a broken lidar and is a missing node.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": '<robot name=""><link name=""/></robot>',
            "use_sim_time": True,
        }],
    )

    robot = WebotsController(
        robot_name="wnav",
        parameters=[{
            "robot_description": os.path.join(share, "resource", "wnav_robot.urdf"),
            # The driver reads time from Webots directly and stamps with it; it must not also try
            # to follow the /clock it publishes.
            "use_sim_time": False,
            "set_robot_state_publisher": True,
        }],
        respawn=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="realtime",
                              description="Webots startup mode"),
        robot_state_publisher, webots, robot,
    ])

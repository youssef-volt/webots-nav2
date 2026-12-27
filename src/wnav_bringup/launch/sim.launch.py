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

    webots = WebotsLauncher(
        world=os.path.join(share, "worlds", "arena.wbt"),
        mode=mode,
        ros2_supervisor=False,
    )

    robot = WebotsController(
        robot_name="wnav",
        parameters=[{
            "robot_description": os.path.join(share, "resource", "wnav_robot.xml"),
            "use_sim_time": True,
        }],
        respawn=True,
    )

    # The lidar sits on the robot's centre line; the drive publishes odom -> base_link itself.
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="screen",
        arguments=["--frame-id", "base_link", "--child-frame-id", "lidar_link"],
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="realtime",
                              description="Webots startup mode"),
        webots, robot, lidar_tf,
    ])

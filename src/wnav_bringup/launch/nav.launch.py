"""The arena, the robot, the drive and Nav2, with the goal left to the caller.

    ros2 launch wnav_bringup nav.launch.py

The map and the parameters are this package's own: `maps/arena.yaml` is the occupancy grid of
`worlds/arena.wbt`, authored from the same coordinates, and `config/nav2_params.yaml` names the
planner and the controller with the `::` form Jazzy's plugin loader has.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("wnav_bringup")
    mode = LaunchConfiguration("mode")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={"mode": mode}.items(),
    )

    # The same half `nav2.launch.py` starts on its own, so the two-command path and the one-command
    # path cannot drift into different parameter files.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav2.launch.py")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="realtime"),
        sim,
        navigation,
    ])

"""Nav2 on this arena's map and parameters, with the robot brought up separately.

    ros2 launch wnav_bringup nav2.launch.py

`nav.launch.py` is the one command for a machine with cores to spare. On a runner with two, starting
Webots and eleven Nav2 nodes in the same second starves the simulator while it loads the world, and
the driver's controller gives up before the robot is listed. This file is the half that comes after
the robot is up, and `check/nav_check.sh` is what starts them in that order.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory("wnav_bringup")
    nav2_share = get_package_share_directory("nav2_bringup")

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "bringup_launch.py")),
            launch_arguments={
                "map": os.path.join(share, "maps", "arena.yaml"),
                "params_file": os.path.join(share, "config", "nav2_params.yaml"),
                "use_sim_time": "true",
                "slam": "False",
                "autostart": "True",
            }.items(),
        ),
    ])

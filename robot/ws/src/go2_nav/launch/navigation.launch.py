"""Autonomous navigation on a saved map.

Assumes the simulator is already running and that it is NOT publishing a static
map->odom transform. AMCL owns that edge once it has localised. Use
go2_bringup/nav.launch.py, which starts both halves correctly.

Set the initial pose in RViz with the "2D Pose Estimate" tool before giving a
goal, otherwise AMCL has no idea where the robot is.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    go2_nav = get_package_share_directory("go2_nav")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    declared_arguments = [
        DeclareLaunchArgument(
            "map",
            description="Path to the map YAML file. Required.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Open RViz with the Nav2 default view.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(go2_nav, "config", "nav2_params.yaml"),
            description="Nav2 parameters.",
        ),
    ]

    scan_converter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "scan_converter.launch.py")
        )
    )

    # Full stack: map server, AMCL, and the navigation servers.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "slam": "False",
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d", os.path.join(nav2_bringup, "rviz", "nav2_default_view.rviz")
        ],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(declared_arguments + [scan_converter, navigation, rviz])

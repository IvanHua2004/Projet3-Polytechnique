"""Live mapping with slam_toolbox, plus the Nav2 servers for obstacle avoidance.

Assumes the simulator is already running and that it is NOT publishing a static
map->odom transform. slam_toolbox owns that edge. go2_bringup/slam.launch.py
starts both halves correctly; use that unless you know why you are not.

There is no map server and no AMCL here. slam_toolbox provides the map and the
localisation while mapping.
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
    slam_toolbox = get_package_share_directory("slam_toolbox")

    declared_arguments = [
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Open RViz with the Nav2 default view.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(go2_nav, "config", "nav2_params.yaml"),
            description="Nav2 parameters.",
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value=os.path.join(go2_nav, "config", "slam_toolbox.yaml"),
            description="slam_toolbox parameters.",
        ),
    ]

    scan_converter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "scan_converter.launch.py")
        )
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "slam_params_file": LaunchConfiguration("slam_params_file"),
        }.items(),
    )

    # The navigation servers only, without the map server and AMCL that
    # bringup_launch.py would also start. slam_toolbox covers both.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": LaunchConfiguration("params_file"),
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

    return LaunchDescription(
        declared_arguments + [scan_converter, mapping, navigation, rviz]
    )

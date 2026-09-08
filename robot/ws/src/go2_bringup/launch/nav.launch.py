"""Go2 simulation navigating autonomously on a map saved earlier.

Runs the simulator plus the full Nav2 stack, including the map server and AMCL
for localisation. Make a map with slam.launch.py first.

    ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml

Set the initial pose in RViz with the "2D Pose Estimate" tool before giving a
goal. AMCL does not know where the robot is until you do.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_nav = get_package_share_directory("go2_nav")
    unitree_go2_description = get_package_share_directory("unitree_go2_description")

    default_world = os.path.join(unitree_go2_description, "worlds", "default.sdf")

    declared_arguments = [
        DeclareLaunchArgument(
            "map",
            description="Path to the map YAML file. Required.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Open RViz with the navigation view.",
        ),
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="Open the Gazebo window. Set false to run headless.",
        ),
        DeclareLaunchArgument(
            "world", default_value=default_world,
            description="Path to the Gazebo world file. Should be the same "
                        "world the map was recorded in.",
        ),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            # AMCL owns map->odom once it has localised. See slam.launch.py.
            "publish_map_odom_tf": "false",
            "rviz": "false",
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    return LaunchDescription(declared_arguments + [simulation, navigation])

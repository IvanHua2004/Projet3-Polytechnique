"""Run the simulator, live mapping, Nav2, and autonomous frontier exploration."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_nav = get_package_share_directory("go2_nav")

    default_world = os.path.join(
        get_package_share_directory("go2_sim_world"),
        "worlds",
        "arena.sdf",
    )

    arguments = [
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Open RViz.",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Open the Gazebo GUI.",
        ),
        DeclareLaunchArgument(
            "world",
            default_value=default_world,
            description="Path to the Gazebo world.",
        ),
        DeclareLaunchArgument(
            "robot_id",
            default_value="go2_1",
            description="Identifier of the robot this exploration node controls.",
        ),
    ]

    # ---------------------------------------------------------
    # 1. Simulation
    # ---------------------------------------------------------

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            "publish_map_odom_tf": "false",
            "rviz": "false",
            "gui": LaunchConfiguration("gui"),
            "world": LaunchConfiguration("world"),
        }.items(),
    )

    # ---------------------------------------------------------
    # 2. SLAM + Nav2 + RViz
    # ---------------------------------------------------------

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "slam.launch.py")
        ),
        launch_arguments={
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    # ---------------------------------------------------------
    # 3. Frontier exploration
    # ---------------------------------------------------------

    explorer = Node(
        package="go2_self_exploration",
        executable="frontier_explorer_node",
        name="frontier_explorer_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "robot_id": LaunchConfiguration("robot_id"),
            }
        ],
    )

    return LaunchDescription(
        arguments
        + [
            simulation,
            navigation,
            explorer,
        ]
    )

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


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
    ]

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

    mapping_and_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "slam.launch.py")
        ),
        launch_arguments={
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    return LaunchDescription(arguments + [simulation, mapping_and_navigation])

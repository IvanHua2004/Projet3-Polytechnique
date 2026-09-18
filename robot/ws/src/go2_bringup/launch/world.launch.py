"""Gazebo and the clock, started once per session.

Separate from robot.launch.py because both are singletons: one physics server,
and exactly one publisher on /clock. Nothing here is namespaced; a second robot
joins this world rather than bringing its own.

sim.launch.py composes this with a single robot and is the everyday entry point.

    ros2 launch go2_bringup world.launch.py
    ros2 launch go2_bringup robot.launch.py namespace:=robot1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    go2_sim_world = get_package_share_directory("go2_sim_world")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

    declared_arguments = [
        DeclareLaunchArgument(
            "world", default_value=default_world,
            description="Path to the Gazebo world file. Defaults to the "
                        "project's bounded arena.",
        ),
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="Open the Gazebo window. Set false to run the physics "
                        "server on its own. With no display reachable the GUI "
                        "aborts and takes the server down with it, so set this "
                        "rather than unsetting DISPLAY.",
        ),
    ]

    # -r starts unpaused, -s runs the server without the Qt GUI.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [LaunchConfiguration("world"), " -r"]
        }.items(),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [LaunchConfiguration("world"), " -r -s"]
        }.items(),
        condition=UnlessCondition(LaunchConfiguration("gui")),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    return LaunchDescription(
        declared_arguments + [gz_sim, gz_sim_headless, clock_bridge]
    )

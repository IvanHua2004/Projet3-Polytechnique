"""Go2 simulation with live mapping.

Runs the simulator, slam_toolbox in async online mode, and the Nav2 navigation
servers so the robot can avoid obstacles while you drive it around building a
map. There is no map server and no AMCL here, because slam_toolbox provides
both the map and the map->odom transform.

Drive with:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

Save the result with:
    ros2 run nav2_map_server map_saver_cli -f src/go2_nav/maps/my_map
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
    go2_sim_world = get_package_share_directory("go2_sim_world")

    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

    declared_arguments = [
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
            description="Path to the Gazebo world file.",
        ),
        # Mapping needs no pre-recorded map, so a random world is safe here and
        # useful: it is how exploration gets tested against something other than
        # the one layout its author was looking at. nav.launch.py deliberately
        # has no such argument.
        DeclareLaunchArgument(
            "randomize", default_value="false",
            description="Generate a fresh random world before starting, for "
                        "R.C.3.",
        ),
        DeclareLaunchArgument(
            "seed", default_value="",
            description="Reproduce a particular random world. Only read when "
                        "randomize is true.",
        ),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            # slam_toolbox owns map->odom. Leaving the static publisher on
            # gives that edge two publishers and the transform tree flickers
            # between them, which looks like SLAM drifting.
            "publish_map_odom_tf": "false",
            # go2_nav brings up its own RViz with the navigation view.
            "rviz": "false",
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
            "randomize": LaunchConfiguration("randomize"),
            "seed": LaunchConfiguration("seed"),
        }.items(),
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "slam.launch.py")
        ),
        launch_arguments={"rviz": LaunchConfiguration("rviz")}.items(),
    )

    return LaunchDescription(declared_arguments + [simulation, mapping])

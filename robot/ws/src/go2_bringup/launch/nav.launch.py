import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def check_map_matches_world(context, *args, **kwargs):
    """Abort when the map was toured on a different world than the one launching."""
    map_yaml = LaunchConfiguration("map").perform(context)
    world = LaunchConfiguration("world").perform(context)
    recorded = None
    try:
        with open(map_yaml) as handle:
            for line in handle:
                if line.startswith("# world:"):
                    recorded = line.split(":", 1)[1].strip()
                    break
                if not line.startswith("#"):
                    break
    except OSError as error:
        raise RuntimeError(f"cannot read the map {map_yaml}: {error}") from error

    if recorded and os.path.abspath(recorded) != os.path.abspath(world):
        raise RuntimeError(
            f"{map_yaml} was made on {recorded}, but this launch is starting "
            f"{world}. AMCL would localise against the wrong map and say "
            f"nothing. Pass world:={recorded}, or map a new world with "
            f"ros2 run go2_nav map_world.")
    return []


def generate_launch_description():
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_nav = get_package_share_directory("go2_nav")
    go2_sim_world = get_package_share_directory("go2_sim_world")

    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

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
            "headless_rendering", default_value="false",
            description="With gui false, render the lidar through EGL instead of "
                        "the X display, for when X is not reachable.",
        ),
        DeclareLaunchArgument(
            "world", default_value=default_world,
            description="Path to the Gazebo world file. Should be the same "
                        "world the map was recorded in.",
        ),
        DeclareLaunchArgument(
            "initial_battery_percent", default_value="100.0",
            description="Battery percentage at simulation startup.",
        ),
        DeclareLaunchArgument(
            "lock_battery_percent", default_value="false",
            description="Keep the simulated battery fixed at initial_battery_percent.",
        ),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            "publish_map_odom_tf": "false",
            "rviz": "false",
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
            "headless_rendering": LaunchConfiguration("headless_rendering"),
            "randomize": "false",
            "initial_battery_percent": LaunchConfiguration("initial_battery_percent"),
            "lock_battery_percent": LaunchConfiguration("lock_battery_percent"),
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

    return LaunchDescription(
        declared_arguments
        + [OpaqueFunction(function=check_map_matches_world),
           simulation, navigation]
    )

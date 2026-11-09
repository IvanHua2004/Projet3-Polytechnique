import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    """Start the simulator, on a random world unless one is named, and SLAM."""
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_nav = get_package_share_directory("go2_nav")
    world = LaunchConfiguration("world").perform(context)
    seed = LaunchConfiguration("seed").perform(context)
    randomize = (
        not world
        or bool(seed)
        or LaunchConfiguration("randomize").perform(context).lower() in ("true", "1", "yes")
    )
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "sim.launch.py")
        ),
        launch_arguments={
            "publish_map_odom_tf": "false",
            "rviz": "false",
            "world": world or os.path.join(
                get_package_share_directory("go2_sim_world"), "worlds", "arena.sdf"),
            "gui": LaunchConfiguration("gui"),
            "headless_rendering": LaunchConfiguration("headless_rendering"),
            "randomize": "true" if randomize else "false",
            "seed": seed,
            "initial_battery_percent": LaunchConfiguration("initial_battery_percent"),
            "lock_battery_percent": LaunchConfiguration("lock_battery_percent"),
        }.items(),
    )
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_nav, "launch", "slam.launch.py")
        ),
        launch_arguments={"rviz": LaunchConfiguration("rviz")}.items(),
    )
    return [simulation, mapping]


def generate_launch_description():
    go2_sim_world = get_package_share_directory("go2_sim_world")
    arena = os.path.join(go2_sim_world, "worlds", "arena.sdf")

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
            "headless_rendering", default_value="false",
            description="With gui false, render the lidar through EGL instead of "
                        "the X display, for when X is not reachable.",
        ),
        DeclareLaunchArgument(
            "world", default_value="",
            description="Gazebo world file to map. Empty, the default, generates "
                        f"a fresh random world. For the hand-written arena: world:={arena}",
        ),
        DeclareLaunchArgument(
            "randomize", default_value="false",
            description="Generate a random world even though world is given.",
        ),
        DeclareLaunchArgument(
            "seed", default_value="",
            description="Rebuild one particular random world, byte for byte. "
                        "Implies a random world.",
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

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])

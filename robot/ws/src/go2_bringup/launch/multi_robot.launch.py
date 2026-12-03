import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROBOT_ARGUMENTS = (
    "command_interface",
    "publish_map_odom_tf",
    "disable_camera",
    "disable_d455",
    "disable_lidar_l1",
    "disable_velodyne_lidar",
    "initial_battery_percent",
    "lock_battery_percent",
)


def launch_setup(context, *args, **kwargs):
    """Create one world and the requested number of namespaced robots."""
    go2_bringup = get_package_share_directory("go2_bringup")

    try:
        num_robots = int(LaunchConfiguration("num_robots").perform(context))
    except ValueError as error:
        raise ValueError("'num_robots' must be a positive integer") from error
    if num_robots < 1:
        raise ValueError("'num_robots' must be a positive integer")

    try:
        start_x = float(LaunchConfiguration("world_init_x").perform(context))
        spacing = float(LaunchConfiguration("robot_spacing").perform(context))
    except ValueError as error:
        raise ValueError("'world_init_x' and 'robot_spacing' must be numbers") from error
    if not math.isfinite(start_x) or not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("'world_init_x' must be finite and 'robot_spacing' must be positive")

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "world.launch.py")
        ),
        launch_arguments={
            **{name: LaunchConfiguration(name)
               for name in ("world", "gui", "randomize", "seed")},
            "gui_wait_for_models": ",".join(
                f"go2_{index + 1}" for index in range(num_robots)),
        }.items(),
    )

    robots = []
    for index in range(num_robots):
        robot_id = f"go2_{index + 1}"
        robot_arguments = {
            name: LaunchConfiguration(name) for name in ROBOT_ARGUMENTS
        }
        robot_arguments.update(
            {
                "namespace": robot_id,
                "robot_name": robot_id,
                "world_init_x": str(start_x + index * spacing),
                "world_init_y": LaunchConfiguration("world_init_y"),
                "world_init_z": LaunchConfiguration("world_init_z"),
                "world_init_heading": LaunchConfiguration("world_init_heading"),
                "home_pose_configured": "true",
                "home_x": str(start_x + index * spacing),
                "home_y": LaunchConfiguration("world_init_y"),
            }
        )
        robots.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(go2_bringup, "launch", "robot.launch.py")
                ),
                launch_arguments=robot_arguments.items(),
            )
        )

    return [world, *robots]


def generate_launch_description():
    """Declare shared world and robot settings."""
    go2_sim_world = get_package_share_directory("go2_sim_world")
    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

    declared_arguments = [
        DeclareLaunchArgument(
            "num_robots",
            default_value="2",
            description="Number of Go2 robots to spawn; IDs are go2_1, go2_2, ...",
        ),
        DeclareLaunchArgument(
            "robot_spacing",
            default_value="2.5",
            description="Distance in metres between consecutive robots along X.",
        ),
        DeclareLaunchArgument(
            "world",
            default_value=default_world,
            description="Path to the Gazebo world file.",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="false",
            description="Run Gazebo headless by default; set true to open its GUI.",
        ),
        DeclareLaunchArgument("randomize", default_value="false"),
        DeclareLaunchArgument("seed", default_value=""),
        DeclareLaunchArgument("world_init_x", default_value="0.0"),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument("world_init_z", default_value="0.25"),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
        DeclareLaunchArgument(
            "initial_battery_percent", default_value="100.0",
            description="Battery percentage at simulation startup.",
        ),
        DeclareLaunchArgument(
            "lock_battery_percent", default_value="false",
            description="Keep the simulated battery fixed at initial_battery_percent.",
        ),
        DeclareLaunchArgument("command_interface", default_value="effort"),
        DeclareLaunchArgument("publish_map_odom_tf", default_value="true"),
        DeclareLaunchArgument("disable_camera", default_value="false"),
        DeclareLaunchArgument("disable_d455", default_value="false"),
        DeclareLaunchArgument("disable_lidar_l1", default_value="true"),
        DeclareLaunchArgument("disable_velodyne_lidar", default_value="false"),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

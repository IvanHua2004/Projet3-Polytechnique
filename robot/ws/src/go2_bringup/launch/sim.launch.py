"""Go2 simulation, without mapping or navigation.

Thin wrapper over unitree_go2_sim's launch file, which is vendored upstream
code. Project defaults belong here rather than in the vendored copy, so that
updating the vendor stays a clean drop-in.

The RealSense D455 and the 4D Lidar L1 are off by default. Both are rendered
sensors, and under software rendering they cost more than the simulation can
afford. The Velodyne stays on because SLAM and Nav2 consume it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# Passed straight through to the vendored launch file.
FORWARDED_ARGUMENTS = (
    "rviz",
    "gui",
    "world",
    "robot_name",
    "world_init_x",
    "world_init_y",
    "world_init_z",
    "world_init_heading",
    "command_interface",
    "publish_map_odom_tf",
    "disable_camera",
    "disable_d455",
    "disable_lidar_l1",
    "disable_velodyne_lidar",
)


def generate_launch_description():
    unitree_go2_sim = get_package_share_directory("unitree_go2_sim")
    go2_sim_world = get_package_share_directory("go2_sim_world")

    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

    declared_arguments = [
        DeclareLaunchArgument(
            "rviz", default_value="false",
            description="Open RViz alongside the simulator. Off by default: "
                        "this launch file is the simulator on its own, and "
                        "rendering RViz as well roughly doubles the cost. "
                        "slam.launch.py and nav.launch.py turn it on, since "
                        "there you need to see the map.",
        ),
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="Open the Gazebo window. Set false to run the physics "
                        "server on its own, for CI or a machine with no display. "
                        "With no display reachable the Gazebo GUI aborts and "
                        "takes the server down with it, so set this rather than "
                        "unsetting DISPLAY.",
        ),
        DeclareLaunchArgument(
            "world", default_value=default_world,
            description="Path to the Gazebo world file. Defaults to the "
                        "project's bounded arena. The vendored open-plane "
                        "world is still reachable with "
                        "world:=$(ros2 pkg prefix --share "
                        "unitree_go2_description)/worlds/default.sdf",
        ),
        DeclareLaunchArgument(
            "robot_name", default_value="go2",
            description="Name the robot is spawned under in Gazebo.",
        ),
        DeclareLaunchArgument("world_init_x", default_value="0.0"),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument(
            "world_init_z", default_value="0.375",
            description="Spawn height. Too low and the robot starts inside the ground.",
        ),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
        DeclareLaunchArgument(
            "command_interface", default_value="effort",
            description="ros2_control joint command interface: effort or position.",
        ),
        DeclareLaunchArgument(
            "publish_map_odom_tf", default_value="true",
            description=(
                "Publish a static map->odom transform. slam.launch.py and "
                "nav.launch.py set this to false, because slam_toolbox and AMCL "
                "publish that transform themselves."
            ),
        ),
        DeclareLaunchArgument(
            "disable_camera", default_value="false",
            description="Leave out the mono camera.",
        ),
        DeclareLaunchArgument(
            "disable_d455", default_value="true",
            description="Leave out the RealSense D455. On by default because "
                        "rendering it is expensive under software rendering.",
        ),
        DeclareLaunchArgument(
            "disable_lidar_l1", default_value="true",
            description="Leave out the 4D Lidar L1. On by default for the same "
                        "reason as the D455.",
        ),
        DeclareLaunchArgument(
            "disable_velodyne_lidar", default_value="false",
            description="Leave out the Velodyne. SLAM and Nav2 need it.",
        ),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(unitree_go2_sim, "launch", "unitree_go2_launch.py")
        ),
        launch_arguments={
            name: LaunchConfiguration(name) for name in FORWARDED_ARGUMENTS
        }.items(),
    )

    return LaunchDescription(declared_arguments + [simulation])

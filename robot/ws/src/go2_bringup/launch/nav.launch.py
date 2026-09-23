"""Go2 simulation navigating autonomously on a map saved earlier.

Runs the simulator plus the full Nav2 stack, including the map server and AMCL
for localisation. Make a map with slam.launch.py first.

    ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml

To navigate a generated world, tour it first with go2_nav's map_world.py, then
pass both halves:

    ros2 launch go2_bringup nav.launch.py \
      world:=/home/ws/worlds_generated/generated.sdf \
      map:=src/go2_nav/maps/generated.yaml

A map made by map_world.py records the world it was toured on. This file checks
that record and refuses to start on a mismatch, because AMCL matching against a
map of somewhere else produces a confidently wrong pose and no error at all.
"""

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

    # Maps saved before this stamp existed, arena.yaml included, carry no
    # record. Nothing to check, and refusing them would be worse than useless.
    if recorded and os.path.abspath(recorded) != os.path.abspath(world):
        raise RuntimeError(
            f"{map_yaml} was made on {recorded}, but this launch is starting "
            f"{world}. AMCL would localise against the wrong map and say "
            f"nothing. Pass world:={recorded}, or map a new world with "
            f"go2_nav/scripts/map_world.py.")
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
            # Random worlds are pinned off further down; see the include.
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
            # Pinned, not merely left undeclared. sim.launch.py declares
            # `randomize`, and an argument declared in an included file is
            # still settable from the parent's command line, so
            # `nav.launch.py randomize:=true` would otherwise reach it. This
            # file loads a map recorded on arena.sdf; a random world would
            # leave AMCL localising against a map of somewhere else.
            "randomize": "false",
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

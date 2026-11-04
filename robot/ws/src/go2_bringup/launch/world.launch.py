import os
import subprocess
import sys

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GENERATED_WORLD = "/home/ws/worlds_generated/generated.sdf"


def _generate(seed, spawns):
    """Run the generator to completion and return the world it wrote.

    Called synchronously rather than as an ExecuteProcess action, so there is no
    window in which Gazebo could open a file that is still being written.
    spawns is "X,Y;X,Y", every point the generator must keep clear for a
    robot; empty keeps the generator's own default, the origin alone.
    """
    script = os.path.join(get_package_prefix("go2_sim_world"),
                          "lib", "go2_sim_world", "generate_world.py")
    command = [sys.executable, script, "--output", GENERATED_WORLD]
    if seed:
        command += ["--seed", seed]
    for spawn in filter(None, spawns.split(";")):
        command += ["--spawn", spawn]
    subprocess.run(command, check=True)
    return GENERATED_WORLD


def launch_setup(context, *args, **kwargs):
    """Resolve the world, generating one first when asked."""
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    randomize = LaunchConfiguration("randomize").perform(context)
    if randomize.lower() in ("true", "1", "yes"):
        world = _generate(LaunchConfiguration("seed").perform(context),
                          LaunchConfiguration("spawns").perform(context))
    else:
        world = LaunchConfiguration("world").perform(context)

    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1", "yes")
    headless = LaunchConfiguration("headless_rendering").perform(context).lower() in (
        "true", "1", "yes")

    gz_args = f"{world} -r" if gui else f"{world} -r -s"
    if headless and not gui:
        gz_args += " --headless-rendering"

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    # Gazebo ticks its clock every 1 ms; every node on sim time handles each
    # /clock message, so the relay passes on only clock_rate per sim second.
    clock_relay = Node(
        package="go2_sim_tools",
        executable="clock_relay",
        name="clock_relay",
        output="screen",
        parameters=[{"rate": float(LaunchConfiguration("clock_rate").perform(context))}],
    )

    # /spawn_obstacle and /remove_obstacle for this world (R.F.18). The world
    # file gives its Gazebo name and the walls the placement rules keep off.
    obstacle_bridge = Node(
        package="go2_sim_tools",
        executable="obstacle_bridge",
        name="obstacle_bridge",
        output="screen",
        parameters=[{"world_file": world, "use_sim_time": True}],
    )

    return [gz_sim, clock_relay, obstacle_bridge]


def generate_launch_description():
    """Declare the arguments and hand over to launch_setup."""
    go2_sim_world = get_package_share_directory("go2_sim_world")
    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")

    declared_arguments = [
        DeclareLaunchArgument(
            "world", default_value=default_world,
            description="Path to the Gazebo world file. Defaults to the "
                        "project's bounded arena. Ignored when randomize is true.",
        ),
        DeclareLaunchArgument(
            "randomize", default_value="false",
            description="Generate a fresh random world before starting, for "
                        "R.C.3. Off by default: nav.launch.py loads a map "
                        "recorded on arena.sdf, and a random world would leave "
                        "AMCL localising against a map of somewhere else.",
        ),
        DeclareLaunchArgument(
            "seed", default_value="",
            description="Reproduce a particular random world. Only read when "
                        "randomize is true; empty means a new world each time.",
        ),
        DeclareLaunchArgument(
            "spawns", default_value="",
            description="Points the random generator keeps clear for robots, as "
                        "X,Y;X,Y. Empty keeps only the origin clear. Only read "
                        "when randomize is true.",
        ),
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="Open the Gazebo window. Set false to run the physics "
                        "server on its own. With no display reachable the GUI "
                        "aborts and takes the server down with it, so set this "
                        "rather than unsetting DISPLAY.",
        ),
        DeclareLaunchArgument(
            "clock_rate", default_value="250",
            description="Times per simulated second /clock is published. "
                        "Gazebo steps every 1 ms, but each of the sixty-odd "
                        "nodes of two robots handles every /clock message: at "
                        "1000 two robots ran at 0.46 of real time with the "
                        "Gazebo window open, at 250 at 0.87.",
        ),
        DeclareLaunchArgument(
            "headless_rendering", default_value="false",
            description="With gui false, render the sensors through EGL instead "
                        "of the X display, so the lidar works where X is not "
                        "reachable: over SSH, or with xhost not opened to the "
                        "container.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

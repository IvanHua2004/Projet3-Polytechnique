import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOT_ARGUMENTS = (
    "world_init_y",
    "world_init_z",
    "world_init_heading",
    "command_interface",
    "disable_camera",
    "disable_d455",
    "disable_lidar_l1",
    "disable_velodyne_lidar",
    "initial_battery_percent",
    "lock_battery_percent",
    "fallback_behavior",
    "heartbeat_timeout_seconds",
    "odom_timeout_seconds",
)


def launch_setup(context, *args, **kwargs):
    """Start one shared world and an independent exploration stack per robot."""
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_nav = get_package_share_directory("go2_nav")
    try:
        num_robots = int(LaunchConfiguration("num_robots").perform(context))
        start_x = float(LaunchConfiguration("world_init_x").perform(context))
        spacing = float(LaunchConfiguration("robot_spacing").perform(context))
        startup_stagger = float(
            LaunchConfiguration("startup_stagger_sec").perform(context)
        )
        nav_startup_delay = float(
            LaunchConfiguration("nav_startup_delay_sec").perform(context)
        )
        nav_stagger = float(LaunchConfiguration("nav_stagger_sec").perform(context))
    except ValueError as error:
        raise ValueError(
            "'num_robots' must be a positive integer and positions/delays must be numbers"
        ) from error
    if num_robots < 1:
        raise ValueError("'num_robots' must be a positive integer")
    if not all(math.isfinite(value) for value in (
        start_x, spacing, startup_stagger, nav_startup_delay, nav_stagger
    )):
        raise ValueError("Spawn positions and startup delays must be finite")
    if spacing <= 0:
        raise ValueError("'robot_spacing' must be positive")
    if startup_stagger < 0 or nav_startup_delay < 0 or nav_stagger < 0:
        raise ValueError("Startup delays must be non-negative")

    world_path = LaunchConfiguration("world").perform(context)
    seed = LaunchConfiguration("seed").perform(context)
    randomize = (
        not world_path
        or bool(seed)
        or LaunchConfiguration("randomize").perform(context).lower() in ("true", "1", "yes")
    )
    start_y = LaunchConfiguration("world_init_y").perform(context)
    spawns = ";".join(f"{start_x + index * spacing},{start_y}" for index in range(num_robots))
    robot_ids = [f"go2_{index + 1}" for index in range(num_robots)]
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "world.launch.py")
        ),
        launch_arguments={
            "world": world_path,
            "randomize": "true" if randomize else "false",
            "seed": seed,
            "spawns": spawns,
            "gui": LaunchConfiguration("gui"),
            "gui_wait_for_models": ",".join(robot_ids),
            "headless_rendering": LaunchConfiguration("headless_rendering"),
        }.items(),
    )

    robot_launches = []
    navigation_launches = []
    mission_controllers = []
    for index, robot_id in enumerate(robot_ids):
        robot_arguments = {name: LaunchConfiguration(name) for name in ROBOT_ARGUMENTS}
        robot_arguments.update(
            {
                "namespace": robot_id,
                "robot_name": robot_id,
                "world_init_x": str(start_x + index * spacing),
                "home_pose_configured": "true",
                "home_x": str(start_x + index * spacing),
                "home_y": start_y,
                "publish_map_odom_tf": "false",
            }
        )
        robot_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_bringup, "launch", "robot.launch.py")
            ),
            launch_arguments=robot_arguments.items(),
        )
        robot_delay = index * startup_stagger
        robot_launches.append(
            robot_launch
            if robot_delay == 0
            else TimerAction(period=robot_delay, actions=[robot_launch])
        )

        navigation_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(go2_nav, "launch", "slam.launch.py")
            ),
            launch_arguments={
                "namespace": robot_id,
                "world_init_x": robot_arguments["world_init_x"],
                "world_init_y": LaunchConfiguration("world_init_y"),
                "world_init_heading": LaunchConfiguration("world_init_heading"),
                "other_robots": ",".join(
                    other for other in robot_ids if other != robot_id),
                "rviz": "false",
                "params_file": LaunchConfiguration("params_file"),
                "slam_params_file": LaunchConfiguration("slam_params_file"),
            }.items(),
        )
        navigation_delay = robot_delay + nav_startup_delay + index * nav_stagger
        navigation_launches.append(
            TimerAction(period=navigation_delay, actions=[navigation_launch])
        )
        mission_controllers.append(
            Node(
                package="go2_controller",
                executable="node_controller",
                name="node_controller",
                namespace=robot_id,
                output="screen",
                parameters=[{"robot_id": robot_id, "use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("web_bridge")),
            )
        )

    map_merger = Node(
        package="go2_nav",
        executable="map_merger",
        name="map_merger",
        output="screen",
        parameters=[{"use_sim_time": True, "robots": ",".join(robot_ids)}],
    )

    rviz_config = os.path.join(
        get_package_share_directory("nav2_bringup"),
        "rviz",
        "nav2_default_view.rviz",
    )
    first_robot = "go2_1"
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=first_robot,
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        remappings=[
            ("/map", f"/{first_robot}/map"),
            ("/scan", f"/{first_robot}/scan"),
            ("/plan", f"/{first_robot}/plan"),
            ("/global_costmap/costmap", f"/{first_robot}/global_costmap/costmap"),
            ("/local_costmap/costmap", f"/{first_robot}/local_costmap/costmap"),
            (
                "/velodyne_points/points",
                f"/{first_robot}/velodyne_points/points",
            ),
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    readiness_monitor = Node(
        package="go2_bringup",
        executable="exploration_readiness_node.py",
        name="exploration_readiness_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "robot_ids": robot_ids,
        }],
    )

    reset_simulation = Node(
        package="go2_bringup",
        executable="reset_simulation_node.py",
        name="reset_simulation_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("web_bridge")),
    )

    return [
        world,
        *robot_launches,
        *navigation_launches,
        *mission_controllers,
        map_merger,
        rviz,
        readiness_monitor,
        reset_simulation,
    ]


def generate_launch_description():
    """Declare shared simulation settings and per-robot exploration options."""
    go2_sim_world = get_package_share_directory("go2_sim_world")
    go2_nav = get_package_share_directory("go2_nav")
    default_world = os.path.join(go2_sim_world, "worlds", "arena.sdf")
    declared_arguments = [
        DeclareLaunchArgument(
            "num_robots",
            default_value="2",
            description="Number of robots to explore independently.",
        ),
        DeclareLaunchArgument(
            "robot_spacing",
            default_value="2.5",
            description="Distance in metres between consecutive robots along X.",
        ),
        DeclareLaunchArgument(
            "startup_stagger_sec",
            default_value="0.0",
            description="Delay between spawning consecutive robots. Zero "
                        "spawns them together; raise it on a machine that "
                        "cannot bring up every robot at once.",
        ),
        DeclareLaunchArgument(
            "nav_startup_delay_sec",
            default_value="15.0",
            description="Delay between spawning a robot and starting its SLAM/Nav2 stack.",
        ),
        DeclareLaunchArgument(
            "nav_stagger_sec",
            default_value="15.0",
            description="Delay between consecutive robots' SLAM/Nav2 stacks. Two "
                        "configuring at once overload the machine, and a Nav2 "
                        "then aborts its bringup and stays inactive.",
        ),
        DeclareLaunchArgument(
            "world",
            default_value="",
            description="Gazebo world file to explore. Empty, the default, "
                        "generates a fresh random world, with every robot's "
                        "spawn kept clear. For the hand-written arena: "
                        f"world:={default_world}",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Open the Gazebo GUI. Set false to run headless, for "
                        "example when no display is reachable.",
        ),
        DeclareLaunchArgument(
            "headless_rendering",
            default_value="false",
            description="With gui false, render the lidar through EGL instead of "
                        "the X display, for when X is not reachable.",
        ),
        DeclareLaunchArgument(
            "randomize",
            default_value="false",
            description="Generate a random world even though world is given.",
        ),
        DeclareLaunchArgument(
            "seed",
            default_value="",
            description="Rebuild one particular random world, byte for byte. "
                        "Implies a random world.",
        ),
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
        DeclareLaunchArgument(
            "disable_camera",
            default_value="false",
            description="Leave out the RGB camera, and with it the semantic map's "
                        "detector, to lighten Gazebo. A patrol also photographs "
                        "its checkpoints with it (R.F.29).",
        ),
        DeclareLaunchArgument("disable_d455", default_value="false"),
        DeclareLaunchArgument("disable_lidar_l1", default_value="true"),
        DeclareLaunchArgument("disable_velodyne_lidar", default_value="false"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(go2_nav, "config", "nav2_params.yaml"),
            description="Nav2 parameters.",
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value=os.path.join(go2_nav, "config", "slam_toolbox.yaml"),
            description="slam_toolbox parameters.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Open RViz displaying go2_1; TF contains every robot.",
        ),
        DeclareLaunchArgument(
            "web_bridge",
            default_value="true",
            description="Start one rosbridge and per-robot mission controllers.",
        ),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument(
            "fallback_behavior", default_value="return_to_base",
            description="Fallback behavior on communication loss: return_to_base or safe_stop.",
        ),
        DeclareLaunchArgument(
            "heartbeat_timeout_seconds", default_value="3.0",
            description="Timeout in seconds before ground station communication is declared lost.",
        ),
        DeclareLaunchArgument(
            "odom_timeout_seconds", default_value="2.0",
            description="Timeout in seconds before robot odometry communication is declared lost.",
        ),
    ]

    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rosbridge_server"),
                "launch",
                "rosbridge_websocket_launch.xml",
            )
        ),
        launch_arguments={
            "port": LaunchConfiguration("rosbridge_port"),
            "services_glob": "'[/*/start_mission, /*/stop_mission, /*/identify, "
                             "/spawn_obstacle, /remove_obstacle, /*/return_home, "
                             "/*/set_battery_threshold, /*/follow_trajectory, /*/set_geofence, "
                             "/*/start_patrol, /reset_simulation]'",
            "topics_sub_glob": "'[/*/robot_state, /*/trajectory_status, /*/safety_alert, "
                               "/*/patrol_snapshot, /*/semantic_objects, /map]'",
            "topics_pub_glob": "'[/*/heartbeat]'",
            "params_glob": "'[]'",
            "default_call_service_timeout": "70.0",
        }.items(),
        condition=IfCondition(LaunchConfiguration("web_bridge")),
    )

    return LaunchDescription(
        declared_arguments
        + [rosbridge, OpaqueFunction(function=launch_setup)]
    )

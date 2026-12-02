import os

from ament_index_python.packages import get_package_share_directory
from go2_bringup.constants.launch_arguments import ROBOT_ARGUMENTS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    go2_bringup = get_package_share_directory("go2_bringup")
    go2_sim_world = get_package_share_directory("go2_sim_world")
    unitree_go2_sim = get_package_share_directory("unitree_go2_sim")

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
                        "server on its own, for CI or a machine with no display, "
                        "rather than unsetting DISPLAY.",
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
            "randomize", default_value="false",
            description="Generate a fresh random world before starting, for "
                        "R.C.3. Two successive launches give two different "
                        "environments without restarting the container.",
        ),
        DeclareLaunchArgument(
            "seed", default_value="",
            description="Reproduce a particular random world. Only read when "
                        "randomize is true.",
        ),
        DeclareLaunchArgument(
            "namespace", default_value="",
            description="Per robot namespace, for example go2_1. Empty, the "
                        "default, reproduces the un-namespaced graph exactly, "
                        "which is what slam.launch.py and nav.launch.py still "
                        "expect.",
        ),
        DeclareLaunchArgument(
            "robot_name", default_value="",
            description="Name the robot is spawned under in Gazebo. Empty "
                        "follows the namespace, or 'go2' when there is none.",
        ),
        DeclareLaunchArgument("world_init_x", default_value="0.0"),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument(
            "world_init_z", default_value="0.25",
            description="Spawn height",
        ),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
        DeclareLaunchArgument(
            "initial_battery_percent", default_value="100.0",
            description="Battery percentage at simulation startup.",
        ),
        DeclareLaunchArgument(
            "lock_battery_percent", default_value="false",
            description="Keep the simulated battery fixed at initial_battery_percent.",
        ),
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
            "disable_d455", default_value="false",
            description="Leave out the RealSense D455, and with it the stop "
                        "short of a drop, which is found in its cloud.",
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
        DeclareLaunchArgument(
            "headless_rendering", default_value="false",
            description="With gui false, render the sensors through EGL instead "
                        "of the X display, for when X is not reachable.",
        ),
        DeclareLaunchArgument(
            "web_bridge", default_value="true",
            description="Start rosbridge and go2_controller, which is what "
                        "lets the web dashboard run missions. Set false to keep "
                        "/cmd_vel to yourself, for teleop or for a test that "
                        "must not be disturbed.",
        ),
        DeclareLaunchArgument(
            "rosbridge_port", default_value="9090",
            description="Port rosbridge listens on. The website backend "
                        "connects to it with roslibpy; see ROSBRIDGE_PORT in "
                        "website/backend/constants/server.py.",
        ),
        DeclareLaunchArgument(
            "fallback_behavior", default_value="return_to_base",
            description="Fallback behavior on communication loss: "
                        "return_to_base or safe_stop.",
        ),
        DeclareLaunchArgument(
            "heartbeat_timeout_seconds", default_value="3.0",
            description="Timeout in seconds before ground station "
                        "communication is declared lost.",
        ),
        DeclareLaunchArgument(
            "odom_timeout_seconds", default_value="2.0",
            description="Timeout in seconds before robot odometry "
                        "communication is declared lost.",
        ),
    ]

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "world.launch.py")
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
            "headless_rendering": LaunchConfiguration("headless_rendering"),
            "randomize": LaunchConfiguration("randomize"),
            "seed": LaunchConfiguration("seed"),
        }.items(),
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "robot.launch.py")
        ),
        launch_arguments={
            name: LaunchConfiguration(name) for name in ROBOT_ARGUMENTS
        }.items(),
    )

    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory("rosbridge_server"),
                         "launch", "rosbridge_websocket_launch.xml")
        ),
        launch_arguments={
            "port": LaunchConfiguration("rosbridge_port"),
            "services_glob": "'[/*/start_mission, /*/stop_mission, /*/identify, "
                             "/spawn_obstacle, /remove_obstacle, /*/return_home, "
                             "/*/set_battery_threshold, /*/follow_trajectory, /*/set_geofence, "
                             "/*/start_patrol]'",
            "topics_sub_glob": "'[/*/robot_state, /*/trajectory_status, /*/safety_alert, "
                               "/*/patrol_snapshot, /*/semantic_objects, /map]'",
            "topics_pub_glob": "'[/*/heartbeat]'",
            "params_glob": "'[]'",
            "default_call_service_timeout": "70.0",
        }.items(),
        condition=IfCondition(LaunchConfiguration("web_bridge")),
    )

    web_bridge = Node(
        package="go2_controller",
        executable="node_controller",
        name="node_controller",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("web_bridge")),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(unitree_go2_sim, "rviz/rviz.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        declared_arguments + [world, robot, rosbridge, web_bridge, rviz]
    )

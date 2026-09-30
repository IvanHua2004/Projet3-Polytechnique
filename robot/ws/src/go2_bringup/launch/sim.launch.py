import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROBOT_ARGUMENTS = (
    "namespace",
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
            description="Per robot namespace, for example robot1. Empty, the "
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
    ]

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_bringup, "launch", "world.launch.py")
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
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

    # The website's way in. rosbridge exposes the ROS graph over a WebSocket,
    # and the backend calls go2_controller's start_mission and stop_mission
    # services through it and subscribes to /robot_state. rosbridge cannot
    # start a process itself, which is why go2_controller exists at all.
    #
    # Only what the backend uses is let through. Unfiltered, any client on the
    # network could publish /cmd_vel or call the controller manager, since this
    # container listens on the host's interfaces. An empty glob means "allow
    # everything" and "[]" means "allow nothing", so the two are not
    # interchangeable. A new backend feature needs its topic or service added
    # here. The inner quotes matter: without them the launch system reads
    # "[...]" as a YAML list, rosbridge expects a string, and both rosbridge
    # and rosapi die at startup.
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory("rosbridge_server"),
                         "launch", "rosbridge_websocket_launch.xml")
        ),
        launch_arguments={
            "port": LaunchConfiguration("rosbridge_port"),
            "services_glob": "'[/start_mission, /stop_mission]'",
            "topics_sub_glob": "'[/robot_state]'",
            "topics_pub_glob": "'[]'",
            "params_glob": "'[]'",
        }.items(),
        condition=IfCondition(LaunchConfiguration("web_bridge")),
    )

    web_bridge = Node(
        package="go2_controller",
        executable="node_controller",
        name="node_controller",
        output="screen",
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

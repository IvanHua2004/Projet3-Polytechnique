import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace, SetRemap
import yaml


def _rewrite_robot_parameters(source_path, destination_path, robot_id, scan):
    with open(source_path) as source:
        parameters = yaml.safe_load(source)

    def rewrite(mapping):
        for key, value in mapping.items():
            if isinstance(value, dict):
                rewrite(value)
            elif key in ("target_frame", "base_frame_id", "robot_base_frame"):
                mapping[key] = f"{robot_id}/base_footprint"
            elif key == "scan_frame_id":
                mapping[key] = f"{robot_id}/base_scan"
            elif key == "base_frame":
                link = "base_link" if value == "base_link" else "base_footprint"
                mapping[key] = f"{robot_id}/{link}"
            elif key in ("odom_frame_id", "odom_frame", "fixed_frame"):
                mapping[key] = f"{robot_id}/odom"
            elif key in ("map_frame", "map_frame_id", "global_frame_id"):
                mapping[key] = f"{robot_id}/map"
            elif key in ("global_frame", "local_frame") and value in ("map", "odom"):
                # local_frame is behavior_server's. Left bare, no "odom" frame
                # exists under a namespace, and every spin and backup recovery
                # fails at once with "robot pose is not available".
                mapping[key] = f"{robot_id}/{value}"
            elif key == "odom_topic":
                mapping[key] = "odom"
            elif key == "scan_topic" or (key == "topic" and value in ("/scan", "scan")):
                # Absolute: a costmap would resolve a relative topic under its
                # own namespace, /<robot>/local_costmap/, where nothing publishes.
                mapping[key] = f"/{robot_id}/{scan}"
            elif key == "topic" and value.lstrip("/") == "velodyne_points/points":
                # Absolute for the same reason: both costmaps read the cloud as
                # well as the collision monitor. Never scan_nav's split: the
                # cloud is the robot's own sensor, other robots included.
                mapping[key] = f"/{robot_id}/velodyne_points/points"
            elif key == "footprint_topic" and value.startswith("/"):
                mapping[key] = value.lstrip("/")

    rewrite(parameters)
    with open(destination_path, "w") as destination:
        yaml.safe_dump(parameters, destination, sort_keys=False)


# Run an included launch under the namespace while keeping TF shared: Nav2
# remaps /tf to the relative tf, which would otherwise move its TF listener
# under /<namespace>/tf, away from the one tree every robot publishes into.
def _in_namespace(action, namespace):
    return GroupAction(
        actions=[
            SetRemap(src="/tf", dst="/tf"),
            SetRemap(src="/tf_static", dst="/tf_static"),
            PushROSNamespace(namespace),
            action,
        ]
    )


def launch_setup(context, *args, **kwargs):
    """Make namespace-specific frame and topic parameters for SLAM and Nav2."""
    go2_nav = get_package_share_directory("go2_nav")
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    params_file = LaunchConfiguration("params_file").perform(context)
    slam_params_file = LaunchConfiguration("slam_params_file").perform(context)
    scan_converter_params_file = os.path.join(
        go2_nav, "config", "pointcloud_to_laserscan.yaml"
    )
    other_robots = LaunchConfiguration("other_robots").perform(context)
    # With other robots, SLAM maps without them, so they leave no obstacle
    # where they once stood, and Nav2 sees each as a safety disc to keep out of.
    split_scan = bool(namespace and other_robots)
    actions = []

    if namespace:
        temp_dir = tempfile.TemporaryDirectory(prefix="go2_slam_")
        rewritten = []
        for source, name, scan in (
            (params_file, "nav2_params.yaml", "scan_nav" if split_scan else "scan"),
            (slam_params_file, "slam_params.yaml", "scan_slam" if split_scan else "scan"),
            (scan_converter_params_file, "pointcloud_to_laserscan.yaml", "scan"),
        ):
            destination = os.path.join(temp_dir.name, name)
            _rewrite_robot_parameters(source, destination, namespace, scan)
            rewritten.append(destination)
        params_file, slam_params_file, scan_converter_params_file = rewritten

        def cleanup(unused_context):
            temp_dir.cleanup()
            return []

        actions.append(
            RegisterEventHandler(
                OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])
            )
        )

    slam_toolbox = get_package_share_directory("slam_toolbox")
    nav2_bringup = get_package_share_directory("nav2_bringup")
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "slam_params_file": slam_params_file,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": "true",
            "params_file": params_file,
        }.items(),
    )
    if split_scan:
        actions.append(
            Node(
                package="go2_nav",
                executable="robot_scan_filter",
                namespace=namespace,
                parameters=[{"use_sim_time": True, "other_robots": other_robots}],
            )
        )
    if namespace:
        slam = _in_namespace(slam, namespace)
        navigation = _in_namespace(navigation, namespace)
        # Each SLAM instance starts its own map at its robot's start pose. Put
        # that map where the robot was spawned in the shared map frame, or
        # every robot would be drawn at the origin.
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_robot_map_tf",
                namespace=namespace,
                arguments=[
                    "--x", LaunchConfiguration("world_init_x"),
                    "--y", LaunchConfiguration("world_init_y"),
                    "--yaw", LaunchConfiguration("world_init_heading"),
                    "--frame-id", "map",
                    "--child-frame-id", f"{namespace}/map",
                ],
                parameters=[{"use_sim_time": True}],
            )
        )

    actions.extend(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(go2_nav, "launch", "scan_converter.launch.py")
                ),
                launch_arguments={
                    "namespace": namespace,
                    "scan_converter_params_file": scan_converter_params_file,
                }.items(),
            ),
            slam,
            navigation,
        ]
    )
    return actions


def generate_launch_description():
    go2_nav = get_package_share_directory("go2_nav")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    declared_arguments = [
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Open RViz with the Nav2 default view.",
        ),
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
            "namespace",
            default_value="",
            description="Robot namespace; frame IDs are prefixed to match it.",
        ),
        DeclareLaunchArgument(
            "world_init_x", default_value="0.0",
            description="Spawn pose of the robot. With a namespace, its own "
                        "<namespace>/map frame is placed there in the shared "
                        "map frame.",
        ),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
        DeclareLaunchArgument(
            "other_robots", default_value="",
            description="Comma separated namespaces of the other robots: "
                        "hidden from SLAM, shown to Nav2 as a safety disc.",
        ),
    ]

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d", os.path.join(nav2_bringup, "rviz", "nav2_default_view.rviz")
        ],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup), rviz]
    )

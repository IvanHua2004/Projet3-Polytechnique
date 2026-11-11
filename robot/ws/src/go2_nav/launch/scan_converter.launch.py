import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The ground filter's output, which the scan, the costmaps and the collision
# monitor read instead of the raw cloud.
OBSTACLE_CLOUD = "velodyne_points/obstacles"


def generate_launch_description():
    go2_nav = get_package_share_directory("go2_nav")
    default_params = os.path.join(
        go2_nav, "config", "pointcloud_to_laserscan.yaml"
    )

    declare_params = DeclareLaunchArgument(
        "scan_converter_params_file",
        default_value=default_params,
        description="Parameters for the point cloud to laser scan conversion.",
    )

    declare_ground_filter_params = DeclareLaunchArgument(
        "ground_filter_params_file",
        default_value=os.path.join(go2_nav, "config", "ground_filter.yaml"),
        description="Parameters for taking the ground out of the cloud.",
    )

    declare_cloud_topic = DeclareLaunchArgument(
        "cloud_topic",
        default_value="velodyne_points/points",
        description="Input PointCloud2 topic.",
    )

    declare_namespace = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Robot namespace. Empty keeps the default single-robot graph.",
    )

    ground_filter = Node(
        package="go2_nav",
        executable="ground_filter",
        name="ground_filter",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[LaunchConfiguration("ground_filter_params_file")],
        remappings=[
            ("cloud_in", LaunchConfiguration("cloud_topic")),
            ("cloud_out", OBSTACLE_CLOUD),
        ],
    )

    scan_converter = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[LaunchConfiguration("scan_converter_params_file")],
        remappings=[
            ("cloud_in", OBSTACLE_CLOUD),
            ("scan", "scan"),
        ],
    )

    return LaunchDescription([
        declare_params, declare_ground_filter_params, declare_cloud_topic,
        declare_namespace, ground_filter, scan_converter,
    ])

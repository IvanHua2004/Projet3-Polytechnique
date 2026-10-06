import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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

    scan_converter = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[LaunchConfiguration("scan_converter_params_file")],
        remappings=[
            ("cloud_in", LaunchConfiguration("cloud_topic")),
            ("scan", "scan"),
        ],
    )

    return LaunchDescription([
        declare_params, declare_cloud_topic, declare_namespace, scan_converter
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("robot_id", default_value="go2_1"),
    ]

    explorer = Node(
        package="go2_self_exploration",
        executable="frontier_explorer_node",
        name="frontier_explorer_node",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "robot_id": ParameterValue(LaunchConfiguration("robot_id"), value_type=str),
        }],
    )

    return LaunchDescription(arguments + [explorer])

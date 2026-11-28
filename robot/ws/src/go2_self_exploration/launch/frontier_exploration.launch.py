"""Launch file for the frontier-based autonomous exploration node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the launch description for ``frontier_explorer_node``.

    Returns:
        Configured ROS 2 launch description with namespace, robot_id, and
        use_sim_time arguments.
    """
    arguments = [
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("robot_id", default_value="go2_1"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
    ]

    explorer = Node(
        package="go2_self_exploration",
        executable="frontier_explorer_node",
        name="frontier_explorer_node",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            "robot_id": ParameterValue(LaunchConfiguration("robot_id"), value_type=str),
        }],
    )

    return LaunchDescription(arguments + [explorer])

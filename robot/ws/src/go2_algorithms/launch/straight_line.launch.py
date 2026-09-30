from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument(
            "robot_id", default_value="go2",
            description="Identifier stamped into every state this node "
                        "publishes on algorithm_state.",
        ),
        DeclareLaunchArgument(
            "forward_speed", default_value="0.15",
            description="Forward velocity in m/s. The gait controller is "
                        "unstable much above 0.3, and below about 0.05 the "
                        "robot shuffles without advancing.",
        ),
        DeclareLaunchArgument(
            "publish_rate", default_value="10.0",
            description="How often the Twist is republished, in Hz. CHAMP "
                        "keeps walking as long as commands keep arriving.",
        ),
    ]

    straight_line = Node(
        package="go2_algorithms",
        executable="straight_line_node",
        name="straight_line_algorithm",
        namespace=LaunchConfiguration("namespace"),
        output="screen",

        parameters=[{
            "robot_id": ParameterValue(
                LaunchConfiguration("robot_id"), value_type=str),
            "forward_speed": ParameterValue(
                LaunchConfiguration("forward_speed"), value_type=float),
            "publish_rate": ParameterValue(
                LaunchConfiguration("publish_rate"), value_type=float),
        }],
    )

    return LaunchDescription(declared_arguments + [straight_line])

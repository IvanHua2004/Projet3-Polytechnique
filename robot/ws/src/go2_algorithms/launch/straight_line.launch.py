"""The straight line algorithm on its own.

node_controller runs this file as a subprocess when the dashboard starts a
mission, and sends it SIGINT when the dashboard ends one. It is a launch file
rather than a bare `ros2 run` so a real algorithm, which will need several
nodes and a parameter file, can replace this one without changing the
controller.

Runnable by hand too, which is the quickest way to check the robot moves at all:

    ros2 launch go2_algorithms straight_line.launch.py
    ros2 launch go2_algorithms straight_line.launch.py forward_speed:=0.3
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_id", default_value="go2",
            description="Identifier stamped into every RobotState this node "
                        "publishes. The dashboard shows it as the robot's name.",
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
        output="screen",
        # A LaunchConfiguration substitution always resolves to a string, and
        # declare_parameter<double> rejects a string with a type error rather
        # than converting it. ParameterValue is what states the intended type,
        # and leaving it out is why "forward_speed:=0.3" would fail at startup.
        parameters=[{
            "robot_id": ParameterValue(
                LaunchConfiguration("robot_id"), value_type=str),
            "forward_speed": ParameterValue(
                LaunchConfiguration("forward_speed"), value_type=float),
            "publish_rate": ParameterValue(
                LaunchConfiguration("publish_rate"), value_type=float),
        }],
        # use_sim_time is deliberately left off. This node stamps nothing and
        # paces itself on the wall clock, so it needs no /clock; turning it on
        # would make it hang whenever the simulation is paused or absent.
    )

    return LaunchDescription(declared_arguments + [straight_line])

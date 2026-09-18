"""One Go2, optionally inside a namespace, joining a world that already runs.

Replaces unitree_go2_sim/launch/unitree_go2_launch.py on our path; that file is
still vendored and still works standalone. `namespace:=""`, the default,
reproduces the un-namespaced graph exactly.

See "Running more than one robot" in robot/README.md for what a namespace moves,
what stays global, and why the description needed patching too.

    ros2 launch go2_bringup world.launch.py
    ros2 launch go2_bringup robot.launch.py namespace:=robot1
    ros2 launch go2_bringup robot.launch.py namespace:=robot2 world_init_x:=2.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace, SetParameter

# ros_gz_bridge uses one name for both the Gazebo and the ROS end and cannot
# remap them apart, so these are prefixed here rather than left to
# PushROSNamespace.
CORE_BRIDGES = (
    "imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
    "gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat",
    "odom/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
    "lf_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "rf_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "lh_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "rh_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
)

CAMERA_BRIDGES = ("rgb_image@sensor_msgs/msg/Image@gz.msgs.Image",)

D455_BRIDGES = (
    "d455/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "d455/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
    "d455/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
    "d455/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
)

LIDAR_L1_BRIDGES = (
    "unitree_lidar/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
)

VELODYNE_BRIDGES = (
    "velodyne_points/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
)


def _bridge(name, specs, prefix, condition=None):
    """Build a parameter_bridge whose topics are absolute and namespace prefixed."""
    return Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name=name,
        output="screen",
        arguments=["/" + prefix + spec for spec in specs],
        condition=condition,
    )


def launch_setup(context, *args, **kwargs):
    """Build the robot, with the namespace resolved to a plain string.

    An OpaqueFunction rather than nested substitutions: the namespace decides
    whether a prefix is present at all, and expressing that with
    PythonExpression would make every topic name in this file unreadable.
    """
    unitree_go2_sim = get_package_share_directory("unitree_go2_sim")
    unitree_go2_description = get_package_share_directory("unitree_go2_description")
    champ_base = get_package_share_directory("champ_base")

    joints_config = os.path.join(unitree_go2_sim, "config/joints/joints.yaml")
    links_config = os.path.join(unitree_go2_sim, "config/links/links.yaml")
    gait_config = os.path.join(unitree_go2_sim, "config/gait/gait.yaml")
    ros_control_config = os.path.join(
        unitree_go2_sim, "config/ros_control/ros_control.yaml"
    )
    model_path = os.path.join(
        unitree_go2_description, "urdf/unitree_go2_robot.xacro"
    )

    namespace = LaunchConfiguration("namespace").perform(context)
    # The same string the xacro computes for the Gazebo side.
    prefix = namespace + "/" if namespace else ""

    # Gazebo refuses two models with the same name, so the model name follows
    # the namespace unless it is given explicitly.
    robot_name = LaunchConfiguration("robot_name").perform(context)
    if not robot_name:
        robot_name = namespace or "go2"

    description_command = Command([
        "xacro ", model_path,
        " robot_controllers:=", ros_control_config,
        " command_interface:=", LaunchConfiguration("command_interface"),
        " namespace:=", namespace,
        " disable_camera:=", LaunchConfiguration("disable_camera"),
        " disable_d455:=", LaunchConfiguration("disable_d455"),
        " disable_lidar_l1:=", LaunchConfiguration("disable_lidar_l1"),
        " disable_velodyne_lidar:=", LaunchConfiguration("disable_velodyne_lidar"),
    ])
    robot_description = {"robot_description": description_command}

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        # Must match the prefix the xacro stamps into every gz_frame_id, or
        # sensor data arrives in a frame TF never heard of.
        parameters=[robot_description, {"frame_prefix": prefix}],
    )

    quadruped_controller_node = Node(
        package="champ_base",
        executable="quadruped_controller_node",
        output="screen",
        parameters=[
            {"gazebo": True},
            {"publish_joint_states": True},
            {"publish_joint_control": True},
            {"publish_foot_contacts": False},
            {"joint_controller_topic": "joint_group_effort_controller/joint_trajectory"},
            {"urdf": description_command},
            joints_config,
            links_config,
            gait_config,
            {"hardware_connected": False},
            {"close_loop_odom": True},
        ],
        # Relative on both sides. An absolute rule, as the vendored launch
        # file had, only matches a node resolved at the root, so under a
        # namespace it silently stops applying.
        remappings=[("cmd_vel/smooth", "cmd_vel")],
    )

    # Subscribes to <foot>_foot_contacts and publishes foot_contacts, all
    # relative, so it follows the namespace with no help.
    foot_contacts_bridge_node = Node(
        package="unitree_application",
        executable="foot_contacts_bridge",
        output="screen",
    )

    # champ's state_estimation and message_relay already build their frame ids
    # from get_namespace(), so they emit robot1/odom and friends unaided.
    state_estimator_node = Node(
        package="champ_base",
        executable="state_estimation_node",
        output="screen",
        parameters=[
            {"orientation_from_imu": True},
            {"urdf": description_command},
            joints_config,
            links_config,
            gait_config,
        ],
    )

    state_manager_node = Node(
        package="go2_state_manager",
        executable="state_manager_node",
        output="screen",
    )

    # robot_localization has no frame prefix parameter, so override the three
    # frame names rather than duplicating the vendored yaml per robot.
    base_to_footprint_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="base_to_footprint_ekf",
        output="screen",
        parameters=[
            os.path.join(champ_base, "config", "ekf", "base_to_footprint.yaml"),
            {
                "odom_frame": prefix + "base_footprint",
                "base_link_frame": prefix + "base_link",
                "world_frame": prefix + "base_footprint",
            },
        ],
        remappings=[("odometry/filtered", "odom/local")],
    )

    footprint_to_odom_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="footprint_to_odom_ekf",
        output="screen",
        parameters=[
            os.path.join(champ_base, "config", "ekf", "footprint_to_odom.yaml"),
            {
                "odom_frame": prefix + "odom",
                "base_link_frame": prefix + "base_footprint",
                "world_frame": prefix + "odom",
            },
        ],
        remappings=[("odometry/filtered", "odom")],
    )

    # map stays shared between robots; only the child frame is per robot.
    map_to_odom_tf_node = Node(
        package="tf2_ros",
        name="map_to_odom_tf_node",
        executable="static_transform_publisher",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "map", "--child-frame-id", prefix + "odom",
        ],
        condition=IfCondition(LaunchConfiguration("publish_map_odom_tf")),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", robot_name,
            # Relative, so it reads /robot1/robot_description.
            "-topic", "robot_description",
            "-x", LaunchConfiguration("world_init_x"),
            "-y", LaunchConfiguration("world_init_y"),
            "-z", LaunchConfiguration("world_init_z"),
            "-Y", LaunchConfiguration("world_init_heading"),
        ],
    )

    bridges = [
        _bridge("gazebo_bridge", CORE_BRIDGES, prefix),
        _bridge("camera_bridge", CAMERA_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_camera"))),
        _bridge("d455_bridge", D455_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_d455"))),
        _bridge("lidar_l1_bridge", LIDAR_L1_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_lidar_l1"))),
        _bridge("velodyne_bridge", VELODYNE_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_velodyne_lidar"))),
    ]

    # Named by the namespace the gz_ros2_control plugin was given in the
    # xacro. Explicit rather than trusting the spawner's relative default.
    controller_manager = "/" + prefix + "controller_manager"

    # Gazebo has to finish loading the model first. These periods come from
    # the vendored launch file and are generous rather than tuned.
    controller_spawner_js = TimerAction(
        period=20.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "--controller-manager", controller_manager,
                    "--controller-manager-timeout", "120",
                    "joint_states_controller",
                ],
            )
        ],
    )

    controller_spawner_effort = TimerAction(
        period=30.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "--controller-manager", controller_manager,
                    "--controller-manager-timeout", "120",
                    "joint_group_effort_controller",
                ],
            )
        ],
    )

    inner = [
        SetParameter(name="use_sim_time", value=True),
        robot_state_publisher_node,
        spawn_robot,
        *bridges,
        quadruped_controller_node,
        foot_contacts_bridge_node,
        state_estimator_node,
        state_manager_node,
        base_to_footprint_ekf,
        footprint_to_odom_ekf,
        map_to_odom_tf_node,
        controller_spawner_js,
        controller_spawner_effort,
    ]

    # PushROSNamespace("") is not the same as no namespace at all, so only push
    # one when there is one to push.
    if namespace:
        inner.insert(0, PushROSNamespace(namespace))

    return [GroupAction(inner)]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "namespace", default_value="",
            description="Per robot namespace, for example robot1. Empty, the "
                        "default, reproduces the un-namespaced graph exactly.",
        ),
        DeclareLaunchArgument(
            "robot_name", default_value="",
            description="Name the robot is spawned under in Gazebo. Empty "
                        "follows the namespace, or 'go2' when there is none. "
                        "Gazebo refuses two models with the same name, so give "
                        "each robot its own.",
        ),
        DeclareLaunchArgument("world_init_x", default_value="0.0"),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument(
            "world_init_z", default_value="0.375",
            description="Spawn height. Too low and the robot starts inside the ground.",
        ),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
        DeclareLaunchArgument(
            "command_interface", default_value="effort",
            description="ros2_control joint command interface: effort or position.",
        ),
        DeclareLaunchArgument(
            "publish_map_odom_tf", default_value="true",
            description="Publish a static map->odom transform. slam.launch.py "
                        "and nav.launch.py set this false, because slam_toolbox "
                        "and AMCL publish that transform themselves.",
        ),
        DeclareLaunchArgument(
            "disable_camera", default_value="false",
            description="Leave out the mono camera.",
        ),
        DeclareLaunchArgument(
            "disable_d455", default_value="true",
            description="Leave out the RealSense D455. On by default because "
                        "rendering it is expensive.",
        ),
        DeclareLaunchArgument(
            "disable_lidar_l1", default_value="true",
            description="Leave out the 4D Lidar L1, for the same reason.",
        ),
        DeclareLaunchArgument(
            "disable_velodyne_lidar", default_value="false",
            description="Leave out the Velodyne. SLAM and Nav2 need it.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

CORE_BRIDGES = (
    "imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
    "gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat",
    "odom/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
    "lf_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "rf_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "lh_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
    "rh_foot_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
)

SPAWNER_RETRIES = 3

# Gazebo to ROS only. Lazy: a raw frame ten times a second is converted only
# while someone listens, which is the state manager during a patrol's pause at
# a checkpoint (R.F.29).
CAMERA_BRIDGES = ("rgb_image@sensor_msgs/msg/Image[gz.msgs.Image",)

# Only the cloud, read by cliff_guard: the bridge converts every topic it is
# given, read or not.
D455_BRIDGES = (
    "d455/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
)

LIDAR_L1_BRIDGES = (
    "unitree_lidar/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
)

VELODYNE_BRIDGES = (
    "velodyne_points/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked",
)


# Build a parameter_bridge whose topics are absolute and namespace prefixed.
def _bridge(name, specs, prefix, condition=None, lazy=False):
    return Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name=name,
        output="screen",
        arguments=["/" + prefix + spec for spec in specs],
        parameters=[{"lazy": lazy}],
        condition=condition,
    )


# Build the robot. An OpaqueFunction so the namespace resolves to a plain
# string: as a substitution it would make every topic name here unreadable.
def _controller_spawner(controller, controller_manager, namespace,
                        retries=SPAWNER_RETRIES):
    """Spawn a controller, and spawn it again if the spawner fails.

    With several robots coming up at once, the answer to load_controller can be
    lost: the controller is loaded, but the spawner times out, asks again, is
    told "already loaded" and exits, leaving the controller unconfigured and
    the robot unable to stand. A fresh spawner skips the load and finishes the
    job.
    """
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        namespace="/" + namespace if namespace else "",
        ros_arguments=["-p", "use_sim_time:=true"],
        arguments=[
            "--controller-manager", controller_manager,
            "--controller-manager-timeout", "120",
            controller,
        ],
    )
    if retries == 0:
        return [spawner]

    def retry_on_failure(event, context):
        if event.returncode == 0 or context.is_shutdown:
            return []
        return _controller_spawner(
            controller, controller_manager, namespace, retries - 1)

    return [
        spawner,
        RegisterEventHandler(
            OnProcessExit(target_action=spawner, on_exit=retry_on_failure)),
    ]


def launch_setup(context, *args, **kwargs):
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
    prefix = namespace + "/" if namespace else ""

    robot_name = LaunchConfiguration("robot_name").perform(context)
    if not robot_name:
        robot_name = namespace or "go2"
    guarded = LaunchConfiguration("disable_d455").perform(context).lower() not in (
        "true", "1")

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
    robot_description = {
        "robot_description": ParameterValue(description_command, value_type=str)
    }

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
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
        # All its topics are relative, so it follows the namespace on its own.
        # With the D455, commands reach the gait only through cliff_guard.
        remappings=[("cmd_vel/smooth", "cmd_vel_safe" if guarded else "cmd_vel")],
    )

    # Stops the robot before a drop: cmd_vel in, cmd_vel_safe out to the gait.
    cliff_guard_node = Node(
        package="go2_nav",
        executable="cliff_guard",
        output="screen",
        parameters=[{
            "robot_id": robot_name,
            "target_frame": prefix + "base_footprint",
            "odom_frame": prefix + "odom",
        }],
        remappings=[("cloud", "d455/points")],
    )

    foot_contacts_bridge_node = Node(
        package="unitree_application",
        executable="foot_contacts_bridge",
        output="screen",
    )

    # champ builds its frame ids from get_namespace(), so no prefix needed.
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

    # A configured home is in world coordinates, the shared map's; a recorded one
    # is in odom's, which starts where the robot's own map does.
    # Nav2 runs exactly when SLAM or AMCL publishes map->odom instead of us.
    nav2_runs = LaunchConfiguration("publish_map_odom_tf").perform(context).lower() not in (
        "true", "1")
    home_configured = LaunchConfiguration("home_pose_configured").perform(context).lower() in (
        "true", "1")
    state_manager_node = Node(
        package="go2_state_manager",
        executable="state_manager_node",
        output="screen",
        parameters=[{"robot_id": robot_name,
                     "home_frame_id": "map" if home_configured else prefix + "map",
                     "initial_battery_percent": LaunchConfiguration("initial_battery_percent"),
                     "lock_battery_percent": LaunchConfiguration("lock_battery_percent"),
                     "wait_for_nav2": nav2_runs,
                     "wait_for_controller": "joint_group_effort_controller",
                     "home_pose_configured": LaunchConfiguration("home_pose_configured"),
                     "home_x": LaunchConfiguration("home_x"),
                     "home_y": LaunchConfiguration("home_y"),
                     "fallback_behavior": LaunchConfiguration("fallback_behavior"),
                     "heartbeat_timeout_seconds": LaunchConfiguration("heartbeat_timeout_seconds"),
                     "odom_timeout_seconds": LaunchConfiguration("odom_timeout_seconds"), }],
    )

    exploration_node = Node(
        package="go2_self_exploration",
        executable="frontier_explorer_node",
        name="frontier_explorer_node",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"robot_id": robot_name},
        ],
    )

    # robot_localization has no frame prefix parameter, so override the three
    # frame names instead of duplicating the yaml per robot.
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

    lidar_odometry = LaunchConfiguration(
        "disable_velodyne_lidar").perform(context).lower() not in ("true", "1")
    # x, y and yaw from the lidar odometry, besides the legs' velocities.
    lidar_odometry_inputs = {
        "odom1": "lidar_odometry/odom",
        "odom1_config": [True, True, False, False, False, True,
                         False, False, False, False, False, False, False, False, False],
    } if lidar_odometry else {}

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
                **lidar_odometry_inputs,
            },
        ],
        remappings=[("odometry/filtered", "odom")],
    )

    # Lidar-inertial odometry: leg odometry alone gave 0.65 to 1.05 of the
    # distance walked and bent the maps (docs/mapping.md). Its own base frame
    # keeps its TF from conflicting with the EKF's.
    lidar_odometry_node = Node(
        package="rko_lio",
        executable="online_node",
        name="lidar_odometry",
        output="screen",
        parameters=[{
            "imu_topic": "/" + prefix + "imu/data",
            "lidar_topic": "/" + prefix + "velodyne_points/points",
            "odom_frame": prefix + "odom",
            "base_frame": prefix + "lidar_odometry_base",
            "odom_topic": "lidar_odometry/odom",
            # base_link to the Velodyne and to the IMU, as in the xacros.
            "extrinsic_lidar2base_quat_xyzw_xyz": [0.0, 0.0, 0.0, 1.0, 0.2, 0.0, 0.1177],
            "extrinsic_imu2base_quat_xyzw_xyz": [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            # Gazebo clouds have no per-point time; voxels sized for 3.2 m corridors.
            "deskew": False,
            "voxel_size": 0.3,
            "min_range": 0.5,
            "max_range": 30.0,
        }],
    )

    # map is shared between robots; only the child frame is per robot.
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
        parameters=[robot_description],
        arguments=[
            "-name", robot_name,
            "-param", "robot_description",
            "-x", LaunchConfiguration("world_init_x"),
            "-y", LaunchConfiguration("world_init_y"),
            "-z", LaunchConfiguration("world_init_z"),
            "-Y", LaunchConfiguration("world_init_heading"),
        ],
    )

    bridges = [
        _bridge("gazebo_bridge", CORE_BRIDGES, prefix),
        _bridge("camera_bridge", CAMERA_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_camera")), lazy=True),
        _bridge("d455_bridge", D455_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_d455"))),
        _bridge("lidar_l1_bridge", LIDAR_L1_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_lidar_l1"))),
        _bridge("velodyne_bridge", VELODYNE_BRIDGES, prefix,
                UnlessCondition(LaunchConfiguration("disable_velodyne_lidar"))),
    ]

    # Absolute, matching the namespace gz_ros2_control was given in the xacro.
    controller_manager = "/" + prefix + "controller_manager"

    controller_spawner_js = TimerAction(
        period=15.0,
        actions=_controller_spawner(
            "joint_states_controller", controller_manager, namespace),
    )

    controller_spawner_effort = TimerAction(
        period=25.0,
        actions=_controller_spawner(
            "joint_group_effort_controller", controller_manager, namespace),
    )

    semantic_detector_node = Node(
        package="go2_semantic_mapping",
        executable="semantic_detector_node",
        name="semantic_detector",
        output="screen",
        parameters=[{
            "robot_id": namespace or "go2_1",
            "map_frame": "map",
            "camera_frame": prefix + "camera_link",
        }],
        remappings=[] if namespace else [("semantic_objects", "/go2_1/semantic_objects")],
        condition=UnlessCondition(LaunchConfiguration("disable_camera")),
    )

    inner = [
        SetParameter(name="use_sim_time", value=True),
        robot_state_publisher_node,
        spawn_robot,
        *bridges,
        quadruped_controller_node,
        *([cliff_guard_node] if guarded else []),
        foot_contacts_bridge_node,
        state_estimator_node,
        state_manager_node,
        exploration_node,
        semantic_detector_node,
        base_to_footprint_ekf,
        footprint_to_odom_ekf,
        *([lidar_odometry_node] if lidar_odometry else []),
        map_to_odom_tf_node,
        controller_spawner_js,
        controller_spawner_effort,
    ]

    # PushROSNamespace("") is not the same as no namespace, so only push a real one.
    if namespace:
        inner.insert(0, PushROSNamespace(namespace))

    return [GroupAction(inner)]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "namespace", default_value="",
            description="Per robot namespace, for example go2_1. Empty, the "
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
            "home_pose_configured", default_value="false",
            description="Use the configured map-frame home pose instead of the "
                        "first odometry pose.",
        ),
        DeclareLaunchArgument("home_x", default_value="0.0"),
        DeclareLaunchArgument("home_y", default_value="0.0"),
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
            description="Publish a static map->odom transform. slam.launch.py "
                        "and nav.launch.py set this false, because slam_toolbox "
                        "and AMCL publish that transform themselves.",
        ),
        DeclareLaunchArgument(
            "disable_camera", default_value="false",
            description="Leave out the mono camera.",
        ),
        DeclareLaunchArgument(
            "disable_d455", default_value="false",
            description="Leave out the RealSense D455 and the cliff guard; the "
                        "gait then takes cmd_vel directly.",
        ),
        DeclareLaunchArgument(
            "disable_lidar_l1", default_value="true",
            description="Leave out the 4D Lidar L1, for the same reason.",
        ),
        DeclareLaunchArgument(
            "disable_velodyne_lidar", default_value="false",
            description="Leave out the Velodyne. SLAM and Nav2 need it.",
        ),
        DeclareLaunchArgument(
            "fallback_behavior", default_value="return_to_base",
            description="Fallback behavior on communication loss: return_to_base or safe_stop.",
        ),
        DeclareLaunchArgument(
            "heartbeat_timeout_seconds", default_value="8.0",
            description="Timeout in seconds before ground station communication is declared lost.",
        ),
        DeclareLaunchArgument(
            "odom_timeout_seconds", default_value="2.0",
            description="Timeout in seconds before robot odometry communication is declared lost.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

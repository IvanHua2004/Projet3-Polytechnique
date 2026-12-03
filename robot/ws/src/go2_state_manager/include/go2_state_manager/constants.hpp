// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstddef>
#include <map>
#include <string>

namespace go2_state_manager
{

struct BehaviorDefinition
{
  std::string start_service;
  std::string stop_service;
};

inline const std::map<std::string, BehaviorDefinition> BEHAVIORS = {
  {"frontier_exploration", {"exploration/start", "exploration/stop"}},
  {"straight_line_test", {"straight_line/start", "straight_line/stop"}},
  {"trajectory_planner", {"trajectory_planner/start", "trajectory_planner/stop"}},
};

inline constexpr const char * DEFAULT_BEHAVIOR = "frontier_exploration";
inline constexpr const char * NODE_NAME = "state_manager";
inline constexpr const char * FALLBACK_ROBOT_ID = "go2";
inline constexpr const char * MAP_FRAME = "map";
inline constexpr const char * SLAM_NODE = "slam_toolbox";
inline constexpr const char * SLAM_PAUSED_PARAMETER = "paused_new_measurements";
inline constexpr const char * FALLBACK_RETURN_TO_BASE = "return_to_base";
inline constexpr const char * FALLBACK_RETURN_HOME = "return_home";
inline constexpr const char * FALLBACK_SAFE_STOP = "safe_stop";

namespace topics
{
inline constexpr const char * STATE = "state";
inline constexpr const char * BODY_POSE = "body_pose";
inline constexpr const char * CMD_VEL = "cmd_vel";
inline constexpr const char * ODOM = "odom";
inline constexpr const char * RAW_ODOM = "odom/raw";
inline constexpr const char * IMU = "imu/data";
inline constexpr const char * HEARTBEAT = "heartbeat";
inline constexpr const char * SAFETY_ALERT = "safety_alert";
inline constexpr const char * CLIFF_STOP = "cliff_stop";
inline constexpr const char * NAV_STATUS = "navigate_to_pose/_action/status";
inline constexpr const char * EXPLORATION_STATUS = "exploration_status";
inline constexpr const char * TRAJECTORY_STATUS = "trajectory_status";
inline constexpr const char * GEOFENCE = "geofence";
inline constexpr const char * PATROL_SNAPSHOT = "patrol_snapshot";
// The mono camera, bridged from Gazebo by robot.launch.py.
inline constexpr const char * CAMERA = "rgb_image";
// This robot's own SLAM map, the only one its Nav2 plans on.
inline constexpr const char * OWN_MAP = "map";
}  // namespace topics

namespace services
{
inline constexpr const char * START_MISSION = "mission_manager/start";
inline constexpr const char * STOP_MISSION = "mission_manager/stop";
inline constexpr const char * SELF_IDENTIFY = "mission_manager/self_identify";
inline constexpr const char * RETURN_HOME = "mission_manager/return_home";
inline constexpr const char * SET_BATTERY_THRESHOLD = "mission_manager/set_battery_threshold";
inline constexpr const char * IDENTIFY = "identify";
inline constexpr const char * DIRECT_RETURN_HOME = "return_home";
inline constexpr const char * DIRECT_SET_BATTERY_THRESHOLD = "set_battery_threshold";
inline constexpr const char * FOLLOW_TRAJECTORY = "follow_trajectory";
inline constexpr const char * SET_GEOFENCE = "set_geofence";
inline constexpr const char * START_PATROL = "start_patrol";
inline constexpr const char * NAV2_IS_ACTIVE = "lifecycle_manager_navigation/is_active";
inline constexpr const char * PAUSE_MAPPING = "slam_toolbox/pause_new_measurements";
inline constexpr const char * NAV2_MANAGE_NODES = "lifecycle_manager_navigation/manage_nodes";
inline constexpr const char * SLAM_GET_STATE = "slam_toolbox/get_state";
inline constexpr const char * SLAM_CHANGE_STATE = "slam_toolbox/change_state";
inline constexpr const char * LIST_CONTROLLERS = "controller_manager/list_controllers";
inline constexpr const char * TRIGGER_FALLBACK = "trigger_fallback";
}  // namespace services

namespace actions
{
inline constexpr const char * NAVIGATE_TO_POSE = "navigate_to_pose";
}  // namespace actions

namespace defaults
{
inline constexpr double INITIAL_BATTERY_PERCENT = 100.0;
inline constexpr bool LOCK_BATTERY_PERCENT = false;
inline constexpr double IDLE_DRAIN_PERCENT_PER_SECOND = 0.0138;
inline constexpr double MOVING_DRAIN_PERCENT_PER_SECOND = 0.0277;
inline constexpr double MOVING_SPEED_THRESHOLD = 0.02;
inline constexpr double HEARTBEAT_TIMEOUT_SECONDS = 3.0;
inline constexpr double ODOM_TIMEOUT_SECONDS = 2.0;
inline constexpr const char * FALLBACK_BEHAVIOR = "return_to_base";
inline constexpr bool ENABLE_HEARTBEAT_CHECK = true;
inline constexpr int NAV_ABORT_LIMIT = 3;
inline constexpr double IDENTIFY_DURATION = 3.0;
inline constexpr double IDENTIFY_AMPLITUDE = 0.25;
inline constexpr double IDENTIFY_FREQUENCY = 1.0;
inline constexpr double HOME_TOLERANCE = 1.0;
inline constexpr const char * HOME_FRAME_ID = MAP_FRAME;
inline constexpr bool HOME_POSE_CONFIGURED = false;
inline constexpr double HOME_X = 0.0;
inline constexpr double HOME_Y = 0.0;
inline constexpr double LOW_BATTERY_THRESHOLD = 30.0;
inline constexpr int MAX_RTH_RETRIES = 2;
inline constexpr int TRAJECTORY_ABORT_LIMIT = 1;
// R.F.29 asks for at least two seconds; one more leaves the camera time to
// send a frame taken after the body has stopped swaying.
inline constexpr double PATROL_DWELL_SECONDS = 3.0;
inline constexpr bool WAIT_FOR_NAV2 = false;
// No controller to wait for: the real robot has no ros2_control.
inline constexpr const char * WAIT_FOR_CONTROLLER = "";
inline constexpr double SLOPE_ENTER_DEG = 4.0;
inline constexpr double SLOPE_EXIT_DEG = 2.0;
inline constexpr double SLOPE_TIME_CONSTANT_SECONDS = 0.5;
inline constexpr double SLOPE_MOVING_SPEED = 0.05;
inline constexpr double ROBOT_RADIUS = 0.35;
// How long a Nav2 without a lifecycle manager to ask is waited for (s) before its action server
// alone makes the robot ready.
inline constexpr double NAV2_SERVICE_GRACE_SEC = 60.0;
// A Nav2 that aborted its bringup is started again after this long (s), this many times.
inline constexpr double NAV2_RESTART_DELAY_SEC = 5.0;
inline constexpr int NAV2_RESTART_LIMIT = 5;
// A SLAM node left unconfigured or inactive this long (s) is taken past by hand. Its lifecycle
// manager takes about 10 s to start configuring it on a loaded machine, and goes from
// configured to active in one call.
inline constexpr double SLAM_STUCK_SEC = 20.0;
}  // namespace defaults

namespace timing
{
using std::chrono::milliseconds;
using std::chrono::seconds;

inline constexpr milliseconds STATE_PUBLISH_PERIOD{500};
inline constexpr seconds NAV2_CHECK_PERIOD{1};
inline constexpr seconds NAV2_CHECK_TIMEOUT{30};
inline constexpr seconds MAPPING_REQUEST_TIMEOUT{10};
inline constexpr seconds NAV2_RESTART_TIMEOUT{90};
inline constexpr seconds SLAM_CHECK_PERIOD{1};
// slam_toolbox's configure takes seconds under load, and it answers nothing meanwhile.
inline constexpr seconds SLAM_REQUEST_TIMEOUT{30};
inline constexpr seconds CONTROLLER_CHECK_PERIOD{1};
inline constexpr seconds CONTROLLER_CHECK_TIMEOUT{5};
inline constexpr seconds BEHAVIOR_SERVICE_WAIT{1};
inline constexpr milliseconds RTH_AFTER_STOP_DELAY{600};
inline constexpr milliseconds RTH_RETRY_DELAY{500};
// Resent at once after an abort, the goal was refused by the same planner
// state and the robot went to ERROR within a second.
inline constexpr seconds RTH_ABORT_RETRY_DELAY{3};
// A walk into the zone Nav2 refuses (not active yet) is sent again this often, this many times.
inline constexpr milliseconds ENTRY_REJECTION_RETRY_DELAY{1000};
inline constexpr int ENTRY_REJECTION_LIMIT = 30;
inline constexpr double FALL_CONFIRM_SECONDS = 0.5;
inline constexpr double CLIFF_GRACE_SECONDS = 2.0;
inline constexpr milliseconds IDENTIFY_FRAME_PERIOD{20};
inline constexpr int RETURNING_LOG_THROTTLE_MS = 2000;
// The 1 Hz debug line (R.C.1): state, battery, pose and distances, every second.
inline constexpr int STATUS_LOG_THROTTLE_MS = 1000;
inline constexpr int TF_FALLBACK_LOG_THROTTLE_MS = 5000;
}  // namespace timing

inline constexpr int QUEUE_DEPTH = 10;
inline constexpr double MIN_BATTERY_PERCENT = 0.0;
inline constexpr double MAX_BATTERY_PERCENT = 100.0;
inline constexpr double MAX_TILT_RAD = 1.05;
// Closer than this to its goal (m) than at best, a robot that tries again is not stuck.
inline constexpr double PROGRESS_DISTANCE = 1.0;
// Moved this far (m), a robot's point of the way into the zone replaces the one it walks to.
inline constexpr double ENTRY_REAIM_DISTANCE = 0.5;
inline constexpr std::size_t GOAL_ID_SIZE = 16;
inline constexpr double MIN_GEOFENCE_AREA = 4.0;
inline constexpr double GEOFENCE_AREA_TOLERANCE = 1e-6;
// min_x, min_y, max_x, max_y
inline constexpr std::size_t OPERATING_AREA_SIZE = 4;
// R.F.29: the robot stands still at least this long at each checkpoint.
inline constexpr double MIN_PATROL_DWELL_SECONDS = 2.0;
// With a single checkpoint the robot would photograph the same spot forever
// without moving: a patrol is a loop.
inline constexpr std::size_t MIN_PATROL_CHECKPOINTS = 2;

}  // namespace go2_state_manager

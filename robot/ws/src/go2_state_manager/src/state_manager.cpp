// Copyright 2026 INF3995-102
#include "go2_state_manager/state_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "go2_state_manager/pose_math.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace go2_state_manager
{

using std::placeholders::_1;
using std::placeholders::_2;

StateManager::StateManager(const rclcpp::NodeOptions & options)
: Node(NODE_NAME, options),
  battery_monitor_(std::chrono::steady_clock::now())
{
  declare_parameters();
  create_interfaces();
}

void StateManager::declare_parameters()
{
  // Parameters make the model tunable in simulation and on a real robot.
  robot_id_ = declare_parameter<std::string>("robot_id", "");
  if (robot_id_.empty()) {
    robot_id_ = get_namespace();
    if (!robot_id_.empty() && robot_id_.front() == '/') {
      robot_id_.erase(0, 1);
    }
  }
  if (robot_id_.empty()) {
    robot_id_ = FALLBACK_ROBOT_ID;
  }

  const double initial_battery =
    declare_parameter<double>("initial_battery_percent", defaults::INITIAL_BATTERY_PERCENT);
  const bool lock_battery_percent =
    declare_parameter<bool>("lock_battery_percent", defaults::LOCK_BATTERY_PERCENT);
  const double idle_drain = declare_parameter<double>(
    "idle_drain_percent_per_second", defaults::IDLE_DRAIN_PERCENT_PER_SECOND);
  const double moving_drain = declare_parameter<double>(
    "moving_drain_percent_per_second", defaults::MOVING_DRAIN_PERCENT_PER_SECOND);
  moving_speed_threshold_ =
    declare_parameter<double>("moving_speed_threshold", defaults::MOVING_SPEED_THRESHOLD);
  declare_parameter<double>("odom_timeout_seconds", defaults::ODOM_TIMEOUT_SECONDS);
  abort_limit_ = declare_parameter<int>("nav_abort_limit", defaults::NAV_ABORT_LIMIT);
  identify_gesture_.duration =
    declare_parameter<double>("identify_duration", defaults::IDENTIFY_DURATION);
  identify_gesture_.amplitude =
    declare_parameter<double>("identify_amplitude", defaults::IDENTIFY_AMPLITUDE);
  identify_gesture_.frequency =
    declare_parameter<double>("identify_frequency", defaults::IDENTIFY_FREQUENCY);
  const double home_tolerance = declare_parameter<double>(
    "home_tolerance", defaults::HOME_TOLERANCE);
  const std::string home_frame_id = declare_parameter<std::string>(
    "home_frame_id", defaults::HOME_FRAME_ID);
  const bool configured_home =
    declare_parameter<bool>("home_pose_configured", defaults::HOME_POSE_CONFIGURED);
  const double configured_home_x = declare_parameter<double>("home_x", defaults::HOME_X);
  const double configured_home_y = declare_parameter<double>("home_y", defaults::HOME_Y);
  const double low_battery_threshold =
    declare_parameter<double>("low_battery_threshold", defaults::LOW_BATTERY_THRESHOLD);
  max_rth_retries_ = declare_parameter<int>("max_rth_retries", defaults::MAX_RTH_RETRIES);
  trajectory_abort_limit_ =
    declare_parameter<int>("trajectory_abort_limit", defaults::TRAJECTORY_ABORT_LIMIT);
  patrol_dwell_ = std::max(
    MIN_PATROL_DWELL_SECONDS,
    declare_parameter<double>("patrol_dwell_seconds", defaults::PATROL_DWELL_SECONDS));
  constexpr double radians_per_degree = M_PI / 180.0;
  slope_detector_ = SlopeDetector(
    {
      declare_parameter<double>("slope_enter_deg", defaults::SLOPE_ENTER_DEG) * radians_per_degree,
      declare_parameter<double>("slope_exit_deg", defaults::SLOPE_EXIT_DEG) * radians_per_degree,
      declare_parameter<double>(
        "slope_time_constant_seconds", defaults::SLOPE_TIME_CONSTANT_SECONDS),
      declare_parameter<double>("slope_moving_speed", defaults::SLOPE_MOVING_SPEED)});
  // NOT_READY until this robot's Nav2 says it is active. Nav2 can abort its
  // own bringup and leave its servers up but inactive. robot.launch.py turns
  // this on when Nav2 runs.
  wait_for_nav2_ = declare_parameter<bool>("wait_for_nav2", defaults::WAIT_FOR_NAV2);
  // Also NOT_READY until this controller is active: Nav2 comes up before the
  // legs do, and a mission started then has a robot that cannot walk.
  // robot.launch.py names the simulation's leg controller.
  wait_for_controller_ =
    declare_parameter<std::string>("wait_for_controller", defaults::WAIT_FOR_CONTROLLER);
  const double robot_radius = declare_parameter<double>("robot_radius", defaults::ROBOT_RADIUS);
  nav2_service_grace_ =
    declare_parameter<double>("nav2_service_grace", defaults::NAV2_SERVICE_GRACE_SEC);
  nav2_restart_delay_ =
    declare_parameter<double>("nav2_restart_delay", defaults::NAV2_RESTART_DELAY_SEC);
  nav2_restart_limit_ =
    declare_parameter<int>("nav2_restart_limit", defaults::NAV2_RESTART_LIMIT);
  // [min_x, min_y, max_x, max_y] in the map frame (R.O.2); empty in simulation.
  const auto area = declare_parameter<std::vector<double>>("operating_area", std::vector<double>{});

  battery_monitor_.configure(
    initial_battery, lock_battery_percent, idle_drain, moving_drain, low_battery_threshold);
  home_tracker_.configure(
    home_tolerance, home_frame_id, configured_home, configured_home_x, configured_home_y);
  geofence_policy_.configure(robot_radius, area);
}

void StateManager::create_interfaces()
{
  // All names are relative on purpose. The launch namespace gives each
  // robot an independent state topic and independent input subscriptions.
  const std::string robot_prefix = "/" + robot_id_ + "/";
  publisher_ = create_publisher<RobotState>(topics::STATE, QUEUE_DEPTH);
  body_pose_publisher_ = create_publisher<geometry_msgs::msg::Pose>(topics::BODY_POSE, QUEUE_DEPTH);
  cmd_vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>(topics::CMD_VEL, QUEUE_DEPTH);
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    topics::ODOM, QUEUE_DEPTH, std::bind(&StateManager::odom_callback, this, _1));
  // Falls are detected from the IMU: odom comes from a 2D filter whose roll
  // and pitch are always zero.
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
    topics::IMU, rclcpp::SensorDataQoS(), std::bind(&StateManager::imu_callback, this, _1));
  own_map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    topics::OWN_MAP, rclcpp::QoS(1).reliable().transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {own_map_ = map;});
  safety_alert_publisher_ =
    create_publisher<go2_msgs::msg::SafetyAlert>(topics::SAFETY_ALERT, QUEUE_DEPTH);
  cliff_stop_subscription_ = create_subscription<go2_msgs::msg::SafetyAlert>(
    topics::CLIFF_STOP, QUEUE_DEPTH,
    [this](const go2_msgs::msg::SafetyAlert & stop) {cliff_stop_callback(stop);});
  nav_status_subscription_ = create_subscription<action_msgs::msg::GoalStatusArray>(
    topics::NAV_STATUS, QUEUE_DEPTH, std::bind(&StateManager::nav_status_callback, this, _1));
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, actions::NAVIGATE_TO_POSE);
  start_mission_service_ = create_service<go2_msgs::srv::StartMission>(
    services::START_MISSION, std::bind(&StateManager::start_mission_callback, this, _1, _2));
  stop_mission_service_ = create_service<go2_msgs::srv::StopMission>(
    services::STOP_MISSION, std::bind(&StateManager::stop_mission_callback, this, _1, _2));
  identify_service_ = create_service<go2_msgs::srv::SelfIdentify>(
    robot_prefix + services::IDENTIFY,
    std::bind(&StateManager::self_identify_callback, this, _1, _2));
  self_identify_service_ = create_service<go2_msgs::srv::SelfIdentify>(
    services::SELF_IDENTIFY, std::bind(&StateManager::self_identify_callback, this, _1, _2));
  direct_return_home_service_ = create_service<go2_msgs::srv::ReturnHome>(
    robot_prefix + services::DIRECT_RETURN_HOME,
    std::bind(&StateManager::return_home_callback, this, _1, _2));
  return_home_service_ = create_service<go2_msgs::srv::ReturnHome>(
    services::RETURN_HOME, std::bind(&StateManager::return_home_callback, this, _1, _2));
  direct_set_battery_threshold_service_ = create_service<go2_msgs::srv::SetBatteryThreshold>(
    robot_prefix + services::DIRECT_SET_BATTERY_THRESHOLD,
    std::bind(&StateManager::set_battery_threshold_callback, this, _1, _2));
  set_battery_threshold_service_ = create_service<go2_msgs::srv::SetBatteryThreshold>(
    services::SET_BATTERY_THRESHOLD,
    std::bind(&StateManager::set_battery_threshold_callback, this, _1, _2));
  follow_trajectory_service_ = create_service<go2_msgs::srv::FollowTrajectory>(
    robot_prefix + services::FOLLOW_TRAJECTORY,
    std::bind(&StateManager::follow_trajectory_callback, this, _1, _2));
  trajectory_status_publisher_ = create_publisher<TrajectoryStatus>(
    robot_prefix + topics::TRAJECTORY_STATUS, QUEUE_DEPTH);
  geofence_publisher_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
    topics::GEOFENCE, rclcpp::QoS(1).reliable().transient_local());
  // None yet: a restarted state manager also clears what its subscribers kept.
  publish_geofence();
  set_geofence_service_ = create_service<go2_msgs::srv::SetGeofence>(
    robot_prefix + services::SET_GEOFENCE,
    std::bind(&StateManager::set_geofence_callback, this, _1, _2));
  start_patrol_service_ = create_service<go2_msgs::srv::StartPatrol>(
    robot_prefix + services::START_PATROL,
    std::bind(&StateManager::start_patrol_callback, this, _1, _2));
  patrol_snapshot_publisher_ = create_publisher<PatrolSnapshot>(
    robot_prefix + topics::PATROL_SNAPSHOT, QUEUE_DEPTH);
  pause_mapping_client_ = create_client<slam_toolbox::srv::Pause>(services::PAUSE_MAPPING);
  slam_parameters_ = std::make_shared<rclcpp::AsyncParametersClient>(this, SLAM_NODE);
  std::string frame_prefix = get_namespace();
  frame_prefix.erase(0, frame_prefix.find_first_not_of('/'));
  robot_frame_ = frame_prefix.empty() ? "base_footprint" : frame_prefix + "/base_footprint";
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);
  fallback_service_ = std::make_unique<FallbackService>(*this, robot_id_, *this);

  // 500 ms is exactly 2 Hz, twice the requested minimum of 1 Hz.
  timer_ = create_wall_timer(
    timing::STATE_PUBLISH_PERIOD, [this]() {
      publish_state(true);
      if (fallback_service_) {
        fallback_service_->check_health();
      }
      // Here, not in publish_state: a transition publishes too, and starting a return home in
      // the middle of one would leave its caller thinking the robot is where it put it.
      return_home_on_low_battery();
      enter_geofence_if_outside();
      reaim_geofence_entry();
      sync_mapping();
    });
  for (const auto & [algorithm_id, definition] : BEHAVIORS) {
    auto & clients = behavior_clients_[algorithm_id];
    clients.start = create_client<go2_msgs::srv::StartExploration>(definition.start_service);
    clients.stop = create_client<go2_msgs::srv::StopExploration>(definition.stop_service);
  }
  exploration_status_subscription_ = create_subscription<go2_msgs::msg::ExplorationStatus>(
    topics::EXPLORATION_STATUS, QUEUE_DEPTH,
    std::bind(&StateManager::exploration_status_callback, this, _1));
  if (wait_for_nav2_) {
    nav2_active_client_ = create_client<std_srvs::srv::Trigger>(services::NAV2_IS_ACTIVE);
    nav2_manage_client_ =
      create_client<nav2_msgs::srv::ManageLifecycleNodes>(services::NAV2_MANAGE_NODES);
    nav2_wait_started_ = std::chrono::steady_clock::now();
    nav2_timer_ = create_wall_timer(
      timing::NAV2_CHECK_PERIOD, std::bind(&StateManager::check_nav2_active, this));
  }
  if (!wait_for_controller_.empty()) {
    list_controllers_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
      services::LIST_CONTROLLERS);
    controller_timer_ = create_wall_timer(
      timing::CONTROLLER_CHECK_PERIOD, std::bind(&StateManager::check_controller_active, this));
  }
}

bool StateManager::ready() const
{
  return (!wait_for_nav2_ || nav2_active_) &&
         (wait_for_controller_.empty() || controller_active_) &&
         (!fallback_service_ || !fallback_service_->is_robot_communication_lost());
}

bool StateManager::execute_return_home(const std::string & reason)
{
  return return_home(reason);
}

void StateManager::execute_safe_stop(const std::string & reason)
{
  perform_safe_stop(reason);
}

void StateManager::report_communication_error(const std::string & reason)
{
  halt_motion();
  transition_to(RobotState::ERROR, reason);
}

bool StateManager::has_initial_pose() const
{
  return home_tracker_.has_home_pose();
}

bool StateManager::is_ready() const
{
  return ready();
}

uint8_t StateManager::current_state() const
{
  return state_;
}

void StateManager::halt_motion()
{
  navigation_active_ = false;
  reset_return_home();
  if (trajectory_goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(trajectory_goal_handle_);
    trajectory_goal_handle_.reset();
  }
  stop_active_behavior();
  stop_robot();
}

void StateManager::perform_safe_stop(const std::string & reason)
{
  halt_motion();
  transition_to(RobotState::IDLE, reason);
}

void StateManager::check_controller_active()
{
  if (controller_check_pending_ &&
    std::chrono::steady_clock::now() - controller_check_sent_ > timing::CONTROLLER_CHECK_TIMEOUT)
  {
    list_controllers_client_->prune_pending_requests();
    controller_check_pending_ = false;
  }
  if (controller_active_ || controller_check_pending_ ||
    !list_controllers_client_->service_is_ready())
  {
    return;
  }
  controller_check_pending_ = true;
  controller_check_sent_ = std::chrono::steady_clock::now();
  list_controllers_client_->async_send_request(
    std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(),
    [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
      controller_check_pending_ = false;
      for (const auto & controller : future.get()->controller) {
        if (controller.name == wait_for_controller_ && controller.state == "active") {
          controller_active_ = true;
          controller_timer_->cancel();
          RCLCPP_INFO(get_logger(), "%s is active", wait_for_controller_.c_str());
          return;
        }
      }
    });
}

void StateManager::check_nav2_active()
{
  // Nav2's NavigateToPose server is up from its configure on, a few seconds before Nav2 takes
  // goals: one sent then is refused. The lifecycle manager's is_active says when, answering once
  // its bringup is over. Only where none has come up after nav2_service_grace does the action
  // server alone do.
  if (!nav2_active_ && !nav2_active_client_->service_is_ready()) {
    if (nav_client_ && nav_client_->action_server_is_ready() &&
      std::chrono::steady_clock::now() - nav2_wait_started_ >
      std::chrono::duration<double>(nav2_service_grace_))
    {
      nav2_active_ = true;
      nav2_timer_->cancel();
      RCLCPP_WARN(
        get_logger(), "No Nav2 lifecycle manager came up within %.0f s; its action server is up, "
        "the robot is taken as ready", nav2_service_grace_);
    }
    return;
  }
  if (nav2_restart_pending_) {
    if (std::chrono::steady_clock::now() - nav2_restart_sent_ < timing::NAV2_RESTART_TIMEOUT) {
      return;
    }
    nav2_manage_client_->prune_pending_requests();
    nav2_restart_pending_ = false;
  }
  if (nav2_check_pending_ &&
    std::chrono::steady_clock::now() - nav2_check_sent_ > timing::NAV2_CHECK_TIMEOUT)
  {
    nav2_active_client_->prune_pending_requests();
    nav2_check_pending_ = false;
  }
  if (nav2_active_ || nav2_check_pending_ || !nav2_active_client_->service_is_ready()) {
    return;
  }
  nav2_check_pending_ = true;
  nav2_check_sent_ = std::chrono::steady_clock::now();
  nav2_active_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      nav2_check_pending_ = false;
      if (future.get()->success) {
        nav2_active_ = true;
        nav2_timer_->cancel();
        RCLCPP_INFO(get_logger(), "Nav2 is active, the robot is ready");
      } else {
        restart_nav2_if_still_inactive();
      }
    });
}

void StateManager::restart_nav2_if_still_inactive()
{
  const auto now = std::chrono::steady_clock::now();
  if (!nav2_inactive_since_) {
    nav2_inactive_since_ = now;
    return;
  }
  if (now - *nav2_inactive_since_ < std::chrono::duration<double>(nav2_restart_delay_) ||
    nav2_gave_up_ || !nav2_manage_client_->service_is_ready())
  {
    return;
  }
  if (nav2_restarts_ >= nav2_restart_limit_) {
    nav2_gave_up_ = true;
    RCLCPP_ERROR(
      get_logger(), "Nav2 is still inactive after %d restarts, the robot stays not ready",
      nav2_restarts_);
    return;
  }
  ++nav2_restarts_;
  nav2_restart_pending_ = true;
  nav2_restart_sent_ = now;
  nav2_inactive_since_.reset();
  RCLCPP_WARN(
    get_logger(), "Nav2 aborted its bringup, starting it again (%d/%d)", nav2_restarts_,
    nav2_restart_limit_);
  // Not RESET first: it gives up on a node that the aborted bringup had not configured yet.
  auto request = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
  request->command = nav2_msgs::srv::ManageLifecycleNodes::Request::STARTUP;
  nav2_manage_client_->async_send_request(
    request, [this](rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedFuture) {
      nav2_restart_pending_ = false;
    });
}

bool StateManager::valid_robot(const std::string & requested_robot_id) const
{
  return requested_robot_id.empty() || requested_robot_id == robot_id_;
}

std::string StateManager::wrong_robot_message(const std::string & requested_robot_id) const
{
  return "Ce robot est " + robot_id_ + ", pas " + requested_robot_id;
}

void StateManager::transition_to(uint8_t next_state, const std::string & reason)
{
  if (state_ == next_state) {
    return;
  }

  if (state_ == RobotState::NAVIGATING && trajectory_status_ == TrajectoryStatus::RUNNING) {
    abandon_trajectory(TrajectoryStatus::CANCELED, reason);
  }

  error_reason_ = next_state == RobotState::ERROR ? reason : "";
  if (next_state == RobotState::ERROR) {
    RCLCPP_ERROR(
      get_logger(), "State transition: %u -> %u (reason: %s)",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
  } else if (!reason.empty()) {
    RCLCPP_INFO(
      get_logger(), "State transition: %u -> %u (reason: %s)",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
  } else {
    RCLCPP_INFO(
      get_logger(), "State transition: %u -> %u",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state));
  }
  state_ = next_state;
  publish_state();
}

void StateManager::stop_robot()
{
  cmd_vel_publisher_->publish(geometry_msgs::msg::Twist());

  geometry_msgs::msg::Pose neutral;
  neutral.orientation.w = 1.0;
  body_pose_publisher_->publish(neutral);
}

void StateManager::publish_state(bool from_timer)
{
  update_battery(from_timer);

  const bool need_home_pose =
    state_ == RobotState::RETURNING || home_tracker_.has_home_pose();
  const auto current = need_home_pose ? current_pose_in_home_frame() : std::nullopt;
  const std::optional<double> home_dist =
    home_tracker_.has_home_pose() ? home_tracker_.distance_to_home(current) : std::nullopt;

  if (state_ == RobotState::RETURNING) {
    const auto & home = home_tracker_.home_pose();
    if (current && home_dist) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), timing::RETURNING_LOG_THROTTLE_MS,
        "Returning home: dist=%.2fm (current: x=%.2f, y=%.2f -> home: x=%.2f, y=%.2f)",
        *home_dist, current->position.x, current->position.y,
        home.position.x, home.position.y);
    } else {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), timing::RETURNING_LOG_THROTTLE_MS,
        "Returning home: pose unavailable (home: x=%.2f, y=%.2f)",
        home.position.x, home.position.y);
    }
  }

  if (!ready_logged_ && has_odom_ && ready() && nav_client_ &&
    nav_client_->action_server_is_ready())
  {
    ready_logged_ = true;
    RCLCPP_INFO(get_logger(), "[%s] All set, ready to explore!", robot_id_.c_str());
  }

  // Publish every timer tick, even when no field changed, so consumers can
  // use the topic frequency itself as a liveness signal.
  RobotState message;
  message.robot_id = robot_id_;
  message.state = state_ == RobotState::IDLE && !ready() ? RobotState::NOT_READY : state_;
  message.battery_percent = static_cast<float>(battery_monitor_.percent());
  message.pose = pose_;
  message.mission_distance = static_cast<float>(mission_distance_);
  message.distance_to_home = static_cast<float>(home_dist.value_or(0.0));
  message.reason = state_ == RobotState::ERROR ? error_reason_ : "";
  message.slope = static_cast<uint8_t>(slope_detector_.slope());
  publisher_->publish(message);
  if (from_timer) {
    publish_trajectory_status();
  }
}

void StateManager::nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr message)
{
  // Nav2 republishes the same terminal status more than once. Store one
  // status per goal so one aborted goal increments the counter only once.
  for (const auto & status : message->status_list) {
    const std::string goal_id = goal_key(status.goal_info.goal_id.uuid);
    const auto previous = goal_statuses_.find(goal_id);
    if (status.status == action_msgs::msg::GoalStatus::STATUS_ABORTED &&
      (previous == goal_statuses_.end() || previous->second != status.status))
    {
      ++consecutive_aborts_;
    }
    if (status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) {
      if (state_ == RobotState::RETURNING) {
        // A step toward a return off the robot's map is not the return; its result says what next.
        if (!rth_goal_id_.empty() && goal_id == rth_goal_id_) {
          consecutive_aborts_ = 0;
          complete_return_home();
        }
      } else {
        consecutive_aborts_ = 0;
      }
    }
    goal_statuses_[goal_id] = status.status;
  }
}

}  // namespace go2_state_manager

RCLCPP_COMPONENTS_REGISTER_NODE(go2_state_manager::StateManager)

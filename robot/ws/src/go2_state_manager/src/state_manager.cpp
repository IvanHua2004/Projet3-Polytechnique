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
#include "go2_state_manager/status_line.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace go2_state_manager
{

using std::placeholders::_1;
using std::placeholders::_2;

StateManager::StateManager(const rclcpp::NodeOptions & options)
: Node(NODE_NAME, options),
  battery_monitor_(std::chrono::steady_clock::now()),
  state_machine_(get_logger())
{
  state_machine_.set_callbacks(
    [this](uint8_t state, const std::string & reason) {on_leaving_state(state, reason);},
    [this]() {publish_state();});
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
  return_home_config_.abort_limit =
    declare_parameter<int>("nav_abort_limit", defaults::NAV_ABORT_LIMIT);
  trajectory_config_.step_limit = return_home_config_.abort_limit;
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
  return_home_config_.max_retries = declare_parameter<int>("max_rth_retries",
      defaults::MAX_RTH_RETRIES);
  trajectory_config_.abort_limit =
    declare_parameter<int>("trajectory_abort_limit", defaults::TRAJECTORY_ABORT_LIMIT);
  patrol_config_.dwell_seconds = std::max(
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
  readiness_config_.wait_for_nav2 =
    declare_parameter<bool>("wait_for_nav2", defaults::WAIT_FOR_NAV2);
  // Also NOT_READY until this controller is active: Nav2 comes up before the
  // legs do, and a mission started then has a robot that cannot walk.
  // robot.launch.py names the simulation's leg controller.
  readiness_config_.wait_for_controller =
    declare_parameter<std::string>("wait_for_controller", defaults::WAIT_FOR_CONTROLLER);
  const double robot_radius = declare_parameter<double>("robot_radius", defaults::ROBOT_RADIUS);
  readiness_config_.service_grace =
    declare_parameter<double>("nav2_service_grace", defaults::NAV2_SERVICE_GRACE_SEC);
  readiness_config_.restart_delay =
    declare_parameter<double>("nav2_restart_delay", defaults::NAV2_RESTART_DELAY_SEC);
  readiness_config_.restart_limit =
    declare_parameter<int>("nav2_restart_limit", defaults::NAV2_RESTART_LIMIT);
  readiness_config_.slam_stuck_delay =
    declare_parameter<double>("slam_stuck_delay", defaults::SLAM_STUCK_SEC);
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
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, actions::NAVIGATE_TO_POSE);
  base_ = std::make_unique<RobotBase>(*this, moving_speed_threshold_);
  return_home_ = std::make_unique<ReturnHome>(
    *this, state_machine_, *base_, home_tracker_, nav_client_, return_home_config_);
  missions_ = std::make_unique<MissionRunner>(*this, robot_id_);
  geofence_ = std::make_unique<GeofenceGuard>(*this, *base_, geofence_policy_);
  trajectory_config_.robot_id = robot_id_;
  trajectory_ = std::make_unique<TrajectoryFollower>(
    *this, state_machine_, *base_, geofence_policy_, nav_client_,
    [this](const go2_nav::ZonePoint & goal) {return geofence_->nav_step(goal);},
    trajectory_config_);
  patrol_config_.robot_id = robot_id_;
  patrol_ = std::make_unique<Patrol>(*this, state_machine_, *trajectory_, patrol_config_);
  identify_ = std::make_unique<IdentifyGesturePlayer>(
    *this, state_machine_, *base_, identify_gesture_);
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    topics::ODOM, QUEUE_DEPTH, std::bind(&StateManager::odom_callback, this, _1));
  // Falls are detected from the IMU: odom comes from a 2D filter whose roll
  // and pitch are always zero.
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
    topics::IMU, rclcpp::SensorDataQoS(), std::bind(&StateManager::imu_callback, this, _1));
  safety_alert_publisher_ =
    create_publisher<go2_msgs::msg::SafetyAlert>(topics::SAFETY_ALERT, QUEUE_DEPTH);
  nav_status_subscription_ = create_subscription<action_msgs::msg::GoalStatusArray>(
    topics::NAV_STATUS, QUEUE_DEPTH, std::bind(&StateManager::nav_status_callback, this, _1));
  readiness_ = std::make_unique<ReadinessMonitor>(*this, nav_client_, readiness_config_);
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
  set_geofence_service_ = create_service<go2_msgs::srv::SetGeofence>(
    robot_prefix + services::SET_GEOFENCE,
    std::bind(&StateManager::set_geofence_callback, this, _1, _2));
  start_patrol_service_ = create_service<go2_msgs::srv::StartPatrol>(
    robot_prefix + services::START_PATROL,
    std::bind(&StateManager::start_patrol_callback, this, _1, _2));
  mapping_ = std::make_unique<MappingPauser>(*this, [this]() {return patrol_->running();});
  fallback_service_ = std::make_unique<FallbackService>(*this, robot_id_, *this);

  // 500 ms is exactly 2 Hz, twice the requested minimum of 1 Hz.
  timer_ = create_wall_timer(
    timing::STATE_PUBLISH_PERIOD, [this]() {
      publish_state(true);
      fallback_service_->check_health();
      // Here, not in publish_state: a transition publishes too, and starting a return home in
      // the middle of one would leave its caller thinking the robot is where it put it.
      return_home_on_low_battery();
      enter_geofence_if_outside();
      reaim_geofence_entry();
      mapping_->sync();
    });
  exploration_status_subscription_ = create_subscription<go2_msgs::msg::ExplorationStatus>(
    topics::EXPLORATION_STATUS, QUEUE_DEPTH,
    std::bind(&StateManager::exploration_status_callback, this, _1));
}

bool StateManager::ready() const
{
  return readiness_->ready() &&
         !(fallback_service_ && fallback_service_->is_robot_communication_lost());
}

bool StateManager::execute_return_home(const std::string & reason)
{
  return return_home(reason);
}

void StateManager::execute_safe_stop(const std::string & reason)
{
  halt_motion();
  state_machine_.transition_to(RobotState::IDLE, reason);
}

void StateManager::report_communication_error(const std::string & reason)
{
  halt_motion();
  state_machine_.transition_to(RobotState::ERROR, reason);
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
  return state_machine_.state();
}

void StateManager::halt_motion()
{
  return_home_->reset();
  missions_->stop_active();
  base_->halt();
}

void StateManager::on_leaving_state(uint8_t state, const std::string & reason)
{
  if (state == RobotState::RETURNING && fallback_service_) {
    fallback_service_->notify_return_home_finished();
  }
  if (state == RobotState::NAVIGATING && trajectory_->running()) {
    trajectory_->abandon(TrajectoryStatus::CANCELED, reason);
  }
}

void StateManager::publish_state(bool from_timer)
{
  update_battery(from_timer);

  const bool need_home_pose =
    state_machine_.is(RobotState::RETURNING) || home_tracker_.has_home_pose();
  const auto current = need_home_pose ? return_home_->current_pose() : std::nullopt;
  const std::optional<double> home_dist =
    home_tracker_.has_home_pose() ? home_tracker_.distance_to_home(current) : std::nullopt;

  if (state_machine_.is(RobotState::RETURNING)) {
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

  if (!ready_logged_ && base_->has_odom() && ready() &&
    readiness_->nav2_server_ready())
  {
    ready_logged_ = true;
    RCLCPP_INFO(get_logger(), "[%s] All set, ready to explore!", robot_id_.c_str());
  }

  // Publish every timer tick, even when no field changed, so consumers can
  // use the topic frequency itself as a liveness signal.
  RobotState message;
  message.robot_id = robot_id_;
  const bool not_ready = state_machine_.is(RobotState::IDLE) && !ready();
  message.state = not_ready ? RobotState::NOT_READY : state_machine_.state();
  message.battery_percent = static_cast<float>(battery_monitor_.percent());
  message.pose = base_->pose();
  message.mission_distance = static_cast<float>(base_->mission_distance());
  message.distance_to_home = static_cast<float>(home_dist.value_or(0.0));
  message.reason = state_machine_.is(RobotState::ERROR) ? state_machine_.error_reason() : "";
  message.slope = static_cast<uint8_t>(slope_detector_.slope());
  publisher_->publish(message);
  if (from_timer) {
    trajectory_->publish_status();
    log_status(message, home_dist);
  }
}

void StateManager::log_status(
  const RobotState & message,
  const std::optional<double> & home_distance)
{
  // Built at each tick, but only every other one goes out: the timer runs at 2 Hz.
  std::optional<TrajectoryProgress> progress;
  if (trajectory_->running()) {
    progress = TrajectoryProgress{trajectory_->index() + 1, trajectory_->waypoints().size()};
  }
  std::optional<geometry_msgs::msg::Pose> pose;
  if (base_->has_odom()) {
    pose = message.pose;
  }
  const StatusSnapshot status{
    robot_id_, message.state, message.battery_percent, battery_monitor_.low_threshold(), pose,
    message.mission_distance, home_distance, slope_detector_.slope(), progress,
    fallback_service_ && fallback_service_->is_ground_station_lost(), message.reason};
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), timing::STATUS_LOG_THROTTLE_MS, "%s", status_line(status).c_str());
}

void StateManager::odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
{
  base_->update(
    *message,
    state_machine_.is(RobotState::EXPLORING) || state_machine_.is(RobotState::RETURNING));

  if (!home_tracker_.has_home_pose()) {
    return_home_->record_initial_pose(*message);
  }
  return_home_->check_arrival();
}

void StateManager::imu_callback(const sensor_msgs::msg::Imu::SharedPtr message)
{
  const rclcpp::Time stamp(message->header.stamp, RCL_ROS_TIME);
  slope_detector_.update(up_in_body(message->orientation), base_->velocity(), stamp.seconds());
  if (const auto tilt = fall_detector_.update(message->orientation, stamp.nanoseconds())) {
    report_fall(*tilt);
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
      if (state_machine_.is(RobotState::RETURNING)) {
        // A step toward a return off the robot's map is not the return; its result says what next.
        if (return_home_->owns_goal(goal_id)) {
          consecutive_aborts_ = 0;
          return_home_->complete();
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

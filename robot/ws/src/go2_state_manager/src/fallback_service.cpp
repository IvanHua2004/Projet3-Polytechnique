// Copyright 2026 INF3995-102
#include "go2_state_manager/fallback_service.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "go2_msgs/msg/robot_state.hpp"

namespace go2_state_manager
{

namespace
{

template<typename ValueT>
ValueT declare_or_get_parameter(
  rclcpp::Node & node, const std::string & name, const ValueT & default_value)
{
  if (!node.has_parameter(name)) {
    return node.declare_parameter<ValueT>(name, default_value);
  }
  return node.get_parameter(name).get_value<ValueT>();
}

}  // namespace

FallbackService::FallbackService(
  rclcpp::Node & node,
  const std::string & robot_id,
  IFallbackHandler & handler)
: node_(node),
  robot_id_(robot_id),
  handler_(handler),
  last_heartbeat_(std::chrono::steady_clock::now())
{
  heartbeat_timeout_ = declare_or_get_parameter<double>(
    node_, "heartbeat_timeout_seconds", defaults::HEARTBEAT_TIMEOUT_SECONDS);
  fallback_behavior_ = declare_or_get_parameter<std::string>(
    node_, "fallback_behavior", defaults::FALLBACK_BEHAVIOR);
  enable_heartbeat_check_ = declare_or_get_parameter<bool>(
    node_, "enable_heartbeat_check", defaults::ENABLE_HEARTBEAT_CHECK);
  odom_timeout_ = declare_or_get_parameter<double>(
    node_, "odom_timeout_seconds", defaults::ODOM_TIMEOUT_SECONDS);

  raw_odom_subscription_ = node_.create_subscription<nav_msgs::msg::Odometry>(
    topics::RAW_ODOM, QUEUE_DEPTH,
    [this](const nav_msgs::msg::Odometry::SharedPtr) {
      on_raw_odometry();
    });

  imu_subscription_ = node_.create_subscription<sensor_msgs::msg::Imu>(
    topics::IMU, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Imu::SharedPtr) {
      on_imu();
    });

  heartbeat_subscription_ = node_.create_subscription<std_msgs::msg::Empty>(
    topics::HEARTBEAT, QUEUE_DEPTH,
    [this](const std_msgs::msg::Empty::SharedPtr) {
      on_heartbeat();
    });

  const std::string direct_heartbeat_topic = "/" + robot_id_ + "/" + topics::HEARTBEAT;
  if (direct_heartbeat_topic != topics::HEARTBEAT &&
    direct_heartbeat_topic != node_.get_namespace() + std::string("/") + topics::HEARTBEAT)
  {
    direct_heartbeat_subscription_ = node_.create_subscription<std_msgs::msg::Empty>(
      direct_heartbeat_topic, QUEUE_DEPTH,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        on_heartbeat();
      });
  }

  const std::string trigger_service_name = "/" + robot_id_ + "/" + services::TRIGGER_FALLBACK;
  trigger_fallback_service_ = node_.create_service<std_srvs::srv::Trigger>(
    trigger_service_name,
    std::bind(
      &FallbackService::handle_trigger_fallback_service, this,
      std::placeholders::_1, std::placeholders::_2));
}

void FallbackService::on_heartbeat()
{
  last_heartbeat_ = std::chrono::steady_clock::now();
  if (!heartbeat_received_) {
    heartbeat_received_ = true;
    RCLCPP_INFO(node_.get_logger(), "Ground station heartbeat detected, link is active");
  }
  if (ground_station_lost_) {
    ground_station_lost_ = false;
    fallback_in_progress_ = false;
    RCLCPP_INFO(node_.get_logger(), "Ground station communication restored");
  }
}

bool FallbackService::sim_clock_started(const rclcpp::Time & now)
{
  // With use_sim_time, the node clock reads zero until the first /clock message. A sample
  // stamped zero would look as old as the whole simulation once the first clock arrives.
  return now.nanoseconds() != 0;
}

void FallbackService::on_raw_odometry()
{
  const auto now = node_.now();
  if (!sim_clock_started(now)) {
    return;
  }
  last_raw_odom_ = now;
  has_raw_odom_ = true;
  restore_robot_communication_if_healthy(now);
}

void FallbackService::on_imu()
{
  const auto now = node_.now();
  if (!sim_clock_started(now)) {
    return;
  }
  last_imu_ = now;
  has_imu_ = true;
  restore_robot_communication_if_healthy(now);
}

void FallbackService::notify_mission_started()
{
  fallback_in_progress_ = false;
}

void FallbackService::notify_mission_stopped()
{
  fallback_in_progress_ = false;
}

void FallbackService::notify_return_home_finished()
{
  fallback_in_progress_ = false;
}

bool FallbackService::can_start_mission() const
{
  return !robot_communication_lost_;
}

bool FallbackService::is_robot_communication_lost() const
{
  return robot_communication_lost_;
}

bool FallbackService::is_ground_station_lost() const
{
  return ground_station_lost_;
}

bool FallbackService::is_fallback_in_progress() const
{
  return fallback_in_progress_;
}

bool FallbackService::raw_odom_timed_out(const rclcpp::Time & now) const
{
  return has_raw_odom_ && (now - last_raw_odom_).seconds() > odom_timeout_;
}

bool FallbackService::imu_timed_out(const rclcpp::Time & now) const
{
  return has_imu_ && (now - last_imu_).seconds() > odom_timeout_;
}

void FallbackService::restore_robot_communication_if_healthy(const rclcpp::Time & now)
{
  if (robot_communication_lost_ && !raw_odom_timed_out(now) && !imu_timed_out(now)) {
    robot_communication_lost_ = false;
    RCLCPP_INFO(
      node_.get_logger(),
      "Communication with robot platform restored (odom/raw and imu/data active)");
  }
}

void FallbackService::check_health()
{
  const auto now_steady = std::chrono::steady_clock::now();
  const auto now_node = node_.now();

  // 1. Robot platform check (odom/raw and imu/data timeouts on the node clock)
  const bool raw_odom_lost = raw_odom_timed_out(now_node);
  const bool imu_lost = imu_timed_out(now_node);
  if (raw_odom_lost || imu_lost) {
    if (!robot_communication_lost_) {
      robot_communication_lost_ = true;
      fallback_in_progress_ = false;
      const char * timed_out_stream =
        (raw_odom_lost && imu_lost) ? "odom/raw and imu/data" :
        (raw_odom_lost ? "odom/raw" : "imu/data");
      const double elapsed = raw_odom_lost ?
        (now_node - last_raw_odom_).seconds() :
        (now_node - last_imu_).seconds();
      RCLCPP_ERROR(
        node_.get_logger(),
        "Communication loss with robot: %s timed out (%.2f s > %.2f s). Halting in ERROR.",
        timed_out_stream, elapsed, odom_timeout_);
      handler_.report_communication_error(
        std::string("Communication loss with robot: ") + timed_out_stream + " timed out");
    }
  } else {
    restore_robot_communication_if_healthy(now_node);
  }

  // 2. Ground station communication check (Heartbeat timeout)
  if (enable_heartbeat_check_ && heartbeat_received_) {
    const double heartbeat_elapsed =
      std::chrono::duration<double>(now_steady - last_heartbeat_).count();

    const uint8_t state = handler_.current_state();
    const bool mission_active =
      state == go2_msgs::msg::RobotState::EXPLORING ||
      state == go2_msgs::msg::RobotState::STARTING ||
      state == go2_msgs::msg::RobotState::NAVIGATING;

    if (heartbeat_elapsed > heartbeat_timeout_) {
      if (!ground_station_lost_) {
        ground_station_lost_ = true;
        RCLCPP_WARN(
          node_.get_logger(),
          "Communication loss with ground station: no heartbeat for %.2f s (timeout: %.2f s)",
          heartbeat_elapsed, heartbeat_timeout_);
      }

      if (mission_active && !fallback_in_progress_ && !robot_communication_lost_) {
        trigger_fallback("ground station timeout");
      }
    }
  }
}

void FallbackService::trigger_fallback(const std::string & trigger_cause)
{
  if (fallback_in_progress_) {
    return;
  }

  RCLCPP_WARN(
    node_.get_logger(),
    "Triggering fallback behavior due to %s: %s",
    trigger_cause.c_str(), fallback_behavior_.c_str());

  if (fallback_behavior_ == FALLBACK_RETURN_TO_BASE ||
    fallback_behavior_ == FALLBACK_RETURN_HOME)
  {
    if (handler_.has_initial_pose() && handler_.is_ready()) {
      fallback_in_progress_ = true;
      const bool started = handler_.execute_return_home(
        "Communication loss (" + trigger_cause + "): returning to base (fallback)");
      if (started) {
        if (handler_.current_state() != go2_msgs::msg::RobotState::RETURNING) {
          fallback_in_progress_ = false;
        }
        return;
      }
      fallback_in_progress_ = false;
      RCLCPP_WARN(node_.get_logger(), "Return to base rejected, falling back to safe stop");
    } else {
      RCLCPP_WARN(
        node_.get_logger(),
        "Cannot return to base (no initial pose or not ready), falling back to safe stop");
    }
  }

  trigger_safe_stop("Communication loss (" + trigger_cause + "): safe stop executed");
}

void FallbackService::trigger_safe_stop(const std::string & reason)
{
  fallback_in_progress_ = true;
  handler_.execute_safe_stop(reason);
  fallback_in_progress_ = false;
}

void FallbackService::handle_trigger_fallback_service(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  trigger_fallback("manual service call");
  response->success = true;
  response->message = "Fallback behavior triggered: " + fallback_behavior_;
}

void FallbackService::set_heartbeat_timeout(double seconds)
{
  heartbeat_timeout_ = seconds;
}

void FallbackService::set_odom_timeout(double seconds)
{
  odom_timeout_ = seconds;
}

void FallbackService::set_fallback_behavior(const std::string & behavior)
{
  fallback_behavior_ = behavior;
}

void FallbackService::set_enable_heartbeat_check(bool enable)
{
  enable_heartbeat_check_ = enable;
}

double FallbackService::heartbeat_timeout() const
{
  return heartbeat_timeout_;
}

double FallbackService::odom_timeout() const
{
  return odom_timeout_;
}

const std::string & FallbackService::fallback_behavior() const
{
  return fallback_behavior_;
}

bool FallbackService::enable_heartbeat_check() const
{
  return enable_heartbeat_check_;
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#include "go2_state_manager/fallback_service.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace go2_state_manager
{

FallbackService::FallbackService(
  rclcpp::Node & node,
  const std::string & robot_id,
  IFallbackHandler & handler)
: node_(node),
  robot_id_(robot_id),
  handler_(handler),
  last_heartbeat_(std::chrono::steady_clock::now())
{
  if (!node_.has_parameter("heartbeat_timeout_seconds")) {
    heartbeat_timeout_ = node_.declare_parameter<double>("heartbeat_timeout_seconds", 3.0);
  } else {
    heartbeat_timeout_ = node_.get_parameter("heartbeat_timeout_seconds").as_double();
  }

  if (!node_.has_parameter("fallback_behavior")) {
    fallback_behavior_ =
      node_.declare_parameter<std::string>("fallback_behavior", "return_to_base");
  } else {
    fallback_behavior_ = node_.get_parameter("fallback_behavior").as_string();
  }

  if (!node_.has_parameter("enable_heartbeat_check")) {
    enable_heartbeat_check_ = node_.declare_parameter<bool>("enable_heartbeat_check", true);
  } else {
    enable_heartbeat_check_ = node_.get_parameter("enable_heartbeat_check").as_bool();
  }

  if (!node_.has_parameter("odom_timeout_seconds")) {
    odom_timeout_ = node_.declare_parameter<double>("odom_timeout_seconds", 2.0);
  } else {
    odom_timeout_ = node_.get_parameter("odom_timeout_seconds").as_double();
  }

  heartbeat_subscription_ = node_.create_subscription<std_msgs::msg::Empty>(
    "heartbeat", 10,
    [this](const std_msgs::msg::Empty::SharedPtr) {
      on_heartbeat();
    });

  const std::string direct_heartbeat_topic = "/" + robot_id_ + "/heartbeat";
  if (direct_heartbeat_topic != "heartbeat" &&
    direct_heartbeat_topic != node_.get_namespace() + std::string("/heartbeat"))
  {
    direct_heartbeat_subscription_ = node_.create_subscription<std_msgs::msg::Empty>(
      direct_heartbeat_topic, 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        on_heartbeat();
      });
  }

  const std::string trigger_service_name = "/" + robot_id_ + "/trigger_fallback";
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

void FallbackService::record_odometry(const rclcpp::Time & odom_time)
{
  last_odom_ = odom_time;
  has_odom_ = true;
  if (robot_communication_lost_) {
    robot_communication_lost_ = false;
    RCLCPP_INFO(node_.get_logger(), "Communication with robot platform restored (odometry active)");
  }
}

void FallbackService::notify_mission_started()
{
  last_heartbeat_ = std::chrono::steady_clock::now();
  ground_station_lost_ = false;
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

void FallbackService::check_health()
{
  const auto now_steady = std::chrono::steady_clock::now();
  const auto now_ros = node_.get_clock()->now();

  // 1. Robot communication check (Odometry timeout)
  if (has_odom_) {
    const double odom_elapsed = (now_ros - last_odom_).seconds();
    if (odom_elapsed > odom_timeout_) {
      if (!robot_communication_lost_) {
        robot_communication_lost_ = true;
        RCLCPP_ERROR(
          node_.get_logger(),
          "Communication loss with robot: odometry timed out (%.2f s > %.2f s). "
          "Executing safe stop.",
          odom_elapsed, odom_timeout_);
        trigger_safe_stop(
          "Communication loss with robot: odometry timed out (" +
          std::to_string(odom_elapsed) + " s)");
        handler_.report_communication_error("Communication loss with robot: odometry timed out");
      }
    } else if (robot_communication_lost_) {
      robot_communication_lost_ = false;
      RCLCPP_INFO(
        node_.get_logger(),
        "Communication with robot platform restored (odometry active)");
    }
  }

  // 2. Ground station communication check (Heartbeat timeout)
  if (enable_heartbeat_check_ && heartbeat_received_) {
    const double heartbeat_elapsed =
      std::chrono::duration<double>(now_steady - last_heartbeat_).count();

    const uint8_t state = handler_.current_state();
    // 1: EXPLORING, 5: STARTING, 7: NAVIGATING (constants from RobotState.msg)
    const bool mission_active = (state == 1 || state == 5 || state == 7);

    if (heartbeat_elapsed > heartbeat_timeout_) {
      if (!ground_station_lost_) {
        ground_station_lost_ = true;
        RCLCPP_WARN(
          node_.get_logger(),
          "Communication loss with ground station: no heartbeat for %.2f s (timeout: %.2f s)",
          heartbeat_elapsed, heartbeat_timeout_);

        if (mission_active && !fallback_in_progress_) {
          trigger_fallback("ground station timeout");
        }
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

  if (fallback_behavior_ == "return_to_base" || fallback_behavior_ == "return_home") {
    if (handler_.has_initial_pose() && handler_.is_ready()) {
      fallback_in_progress_ = true;
      const bool started = handler_.execute_return_home(
        "Communication loss (" + trigger_cause + "): returning to base (fallback)");
      if (started) {
        return;
      }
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

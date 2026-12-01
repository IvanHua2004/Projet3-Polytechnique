// Copyright 2026 INF3995-102
#include <chrono>
#include <memory>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::update_battery(bool from_timer)
{
  // Angular motion counts as movement too: rotations consume more power
  // even when the planar linear velocity is near zero.
  const bool moving = linear_speed_ > moving_speed_threshold_ ||
    angular_speed_ > moving_speed_threshold_;
  // Use elapsed time instead of subtracting a fixed amount per callback so
  // battery drain remains correct if the executor is delayed.
  const bool at_minimum = battery_monitor_.update(
    std::chrono::steady_clock::now(), moving, !(from_timer && !has_odom_));

  if (at_minimum) {
    stop_for_depleted_battery();
  } else if (battery_monitor_.is_depleted()) {
    stop_robot();
  }
}

void StateManager::stop_for_depleted_battery()
{
  if (!battery_monitor_.try_mark_depleted()) {
    return;
  }
  navigation_active_ = false;
  cancel_rth_retry();
  cancel_rth_goal();
  stop_active_behavior();
  stop_robot();
  transition_to(RobotState::IDLE, "Battery depleted; mission stopped and robot halted");
  RCLCPP_WARN(get_logger(), "Battery depleted; cancelling navigation and holding zero velocity");
}

void StateManager::return_home_on_low_battery()
{
  const bool mission_pending = mission_start_pending_ || mission_stop_pending_;
  if (!battery_monitor_.should_trigger_return_home(state_, mission_pending, away_from_home())) {
    return;
  }
  RCLCPP_WARN(
    get_logger(),
    "Battery level (%.1f%%) hit threshold (%.1f%%). Triggering automatic Return-to-Home.",
    battery_monitor_.percent(), battery_monitor_.low_threshold());
  return_home();
}

bool StateManager::away_from_home() const
{
  return home_tracker_.is_away(distance_to_home());
}

bool StateManager::is_battery_low() const
{
  return battery_monitor_.is_low();
}

void StateManager::set_battery_threshold_callback(
  const std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Request> request,
  std::shared_ptr<go2_msgs::srv::SetBatteryThreshold::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  if (!battery_monitor_.set_low_threshold(static_cast<double>(request->threshold))) {
    response->success = false;
    response->message = "Threshold must be between 0 and 100";
    return;
  }
  RCLCPP_INFO(
    get_logger(), "Low battery threshold updated to %.1f%%", battery_monitor_.low_threshold());
  response->success = true;
  response->message = "Battery threshold updated";
}

}  // namespace go2_state_manager

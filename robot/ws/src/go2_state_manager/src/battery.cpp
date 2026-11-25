// Copyright 2026 INF3995-102
#include <algorithm>
#include <chrono>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::update_battery(bool from_timer)
{
  // Use elapsed time instead of subtracting a fixed amount per callback so
  // battery drain remains correct if the executor is delayed.
  if (!lock_battery_percent_ && !(from_timer && !has_odom_)) {
    const auto now_steady = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now_steady - last_update_).count();
    last_update_ = now_steady;
    // Angular motion counts as movement too: rotations consume more power
    // even when the planar linear velocity is near zero.
    const bool moving = linear_speed_ > moving_speed_threshold_ ||
      angular_speed_ > moving_speed_threshold_;
    const double discharged =
      discharged_percent(BatteryDrain{idle_drain_, moving_drain_}, moving, elapsed);
    battery_percent_ = std::max(MIN_BATTERY_PERCENT, battery_percent_ - discharged);
    total_discharged_percent_ += discharged;
  } else {
    battery_percent_ = clamp_battery_percent(initial_battery_);
  }

  if (battery_percent_ <= MIN_BATTERY_PERCENT) {
    battery_percent_ = MIN_BATTERY_PERCENT;
    stop_for_depleted_battery();
  } else if (battery_depleted_) {
    stop_robot();
  }
}

void StateManager::stop_for_depleted_battery()
{
  if (battery_depleted_) {
    return;
  }
  battery_depleted_ = true;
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
  // The short walk into the safety zone is not a mission.
  if ((state_ == RobotState::EXPLORING ||
    (state_ == RobotState::NAVIGATING && !entering_geofence_)) &&
    battery_percent_ <= low_battery_threshold_)
  {
    RCLCPP_WARN(
      get_logger(),
      "Battery level (%.1f%%) hit threshold (%.1f%%). Triggering automatic Return-to-Home.",
      battery_percent_, low_battery_threshold_);
    return_home();
  }
}

}  // namespace go2_state_manager

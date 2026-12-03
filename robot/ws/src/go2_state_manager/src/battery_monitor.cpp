// Copyright 2026 INF3995-102
#include "go2_state_manager/battery_monitor.hpp"

#include <algorithm>
#include <cmath>

#include "go2_msgs/msg/robot_state.hpp"

namespace go2_state_manager
{

using RobotState = go2_msgs::msg::RobotState;

BatteryMonitor::BatteryMonitor(std::chrono::steady_clock::time_point now)
: last_update_(now)
{
}

void BatteryMonitor::configure(
  double initial_percent, bool lock_percent, double idle_drain,
  double moving_drain, double low_threshold)
{
  initial_percent_ = initial_percent;
  lock_percent_ = lock_percent;
  drain_ = BatteryDrain{idle_drain, moving_drain};
  low_threshold_ = low_threshold;
  percent_ = clamp_battery_percent(initial_percent_);
}

bool BatteryMonitor::update(
  std::chrono::steady_clock::time_point now, bool moving, bool can_discharge)
{
  if (!lock_percent_ && can_discharge) {
    const double elapsed = std::chrono::duration<double>(now - last_update_).count();
    last_update_ = now;
    const double discharged = discharged_percent(drain_, moving, elapsed);
    percent_ = std::max(MIN_BATTERY_PERCENT, percent_ - discharged);
    total_discharged_ += discharged;
  } else {
    percent_ = clamp_battery_percent(initial_percent_);
  }

  if (percent_ <= MIN_BATTERY_PERCENT) {
    percent_ = MIN_BATTERY_PERCENT;
    return true;
  }
  return false;
}

bool BatteryMonitor::try_mark_depleted()
{
  if (depleted_) {
    return false;
  }
  depleted_ = true;
  return true;
}

bool BatteryMonitor::should_trigger_return_home(
  uint8_t state, bool mission_pending, bool away_from_home)
{
  if (!is_low()) {
    return_sent_ = false;
    return false;
  }
  // Crossing the threshold on the way home: that return is the one the battery calls for.
  if (state == RobotState::RETURNING) {
    return_sent_ = true;
    return false;
  }
  const bool on_mission = state == RobotState::EXPLORING || state == RobotState::NAVIGATING;
  // Left away from its base (an exploration that ended there), once: an operator who stops that
  // walk is not overruled at the next tick.
  const bool idle_away = state == RobotState::IDLE && !return_sent_ &&
    !depleted_ && !mission_pending && away_from_home;
  return on_mission || idle_away;
}

void BatteryMonitor::on_return_home_started()
{
  if (is_low()) {
    return_sent_ = true;
  }
}

bool BatteryMonitor::set_low_threshold(double threshold)
{
  if (!std::isfinite(threshold) || threshold < MIN_BATTERY_PERCENT ||
    threshold > MAX_BATTERY_PERCENT)
  {
    return false;
  }
  low_threshold_ = threshold;
  return true;
}

double BatteryMonitor::percent() const
{
  return percent_;
}

void BatteryMonitor::set_percent(double percent)
{
  percent_ = percent;
}

double BatteryMonitor::low_threshold() const
{
  return low_threshold_;
}

bool BatteryMonitor::is_low() const
{
  return percent_ <= low_threshold_;
}

bool BatteryMonitor::is_depleted() const
{
  return depleted_;
}

double BatteryMonitor::total_discharged() const
{
  return total_discharged_;
}

bool BatteryMonitor::return_sent() const
{
  return return_sent_;
}

void BatteryMonitor::set_last_update(std::chrono::steady_clock::time_point time_point)
{
  last_update_ = time_point;
}

}  // namespace go2_state_manager

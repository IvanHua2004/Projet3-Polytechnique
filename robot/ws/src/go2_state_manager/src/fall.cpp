// Copyright 2026 INF3995-102
#include <cmath>
#include <cstddef>
#include <cstdio>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

namespace
{
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr std::size_t FALL_REASON_SIZE = 96;
}  // namespace

// Goes to ERROR and alerts the ground station once per fall.
void StateManager::report_fall(const Tilt & tilt)
{
  char reason[FALL_REASON_SIZE];
  std::snprintf(
    reason, sizeof(reason), "Le robot est tombé (roulis %.0f°, tangage %.0f°)",
    tilt.roll * RAD_TO_DEG, tilt.pitch * RAD_TO_DEG);
  // Whatever was driving the robot (exploration, return home) must stop too,
  // or it keeps sending velocity commands to a robot lying on its side.
  base_->set_navigation_active(false);
  return_home_->reset();
  missions_->stop_active();
  base_->stop();

  // The alert goes out before ERROR: the ground station ends the robot's
  // mission on ERROR and would then drop the alert from the mission log.
  go2_msgs::msg::SafetyAlert alert;
  alert.robot_id = robot_id_;
  alert.cause = go2_msgs::msg::SafetyAlert::FALLEN;
  alert.stamp = get_clock()->now();
  safety_alert_publisher_->publish(alert);

  state_machine_.transition_to(RobotState::ERROR, reason);
}

}  // namespace go2_state_manager

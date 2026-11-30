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

// Tilted past MAX_TILT_RAD for FALL_CONFIRM_SECONDS is a fall, a shorter tilt
// only a stumble.
void StateManager::imu_callback(const sensor_msgs::msg::Imu::SharedPtr message)
{
  const Tilt tilt = tilt_of(message->orientation);
  const rclcpp::Time stamp(message->header.stamp, RCL_ROS_TIME);
  slope_detector_.update(up_in_body(message->orientation), velocity_, stamp.seconds());
  if (std::abs(tilt.roll) <= MAX_TILT_RAD && std::abs(tilt.pitch) <= MAX_TILT_RAD) {
    tilted_since_.reset();
    return;
  }
  if (!tilted_since_) {
    tilted_since_ = stamp;
  }
  if ((stamp - *tilted_since_).seconds() < timing::FALL_CONFIRM_SECONDS || fall_reported_) {
    return;
  }
  report_fall(tilt);
}

// Goes to ERROR and alerts the ground station once per fall.
void StateManager::report_fall(const Tilt & tilt)
{
  fall_reported_ = true;
  char reason[FALL_REASON_SIZE];
  std::snprintf(
    reason, sizeof(reason), "Le robot est tombé (roulis %.0f°, tangage %.0f°)",
    tilt.roll * RAD_TO_DEG, tilt.pitch * RAD_TO_DEG);
  // Whatever was driving the robot (exploration, return home) must stop too,
  // or it keeps sending velocity commands to a robot lying on its side.
  navigation_active_ = false;
  reset_return_home();
  stop_active_behavior();
  stop_robot();

  // The alert goes out before ERROR: the ground station ends the robot's
  // mission on ERROR and would then drop the alert from the mission log.
  go2_msgs::msg::SafetyAlert alert;
  alert.robot_id = robot_id_;
  alert.cause = go2_msgs::msg::SafetyAlert::FALLEN;
  alert.stamp = get_clock()->now();
  safety_alert_publisher_->publish(alert);

  transition_to(RobotState::ERROR, reason);
}

}  // namespace go2_state_manager

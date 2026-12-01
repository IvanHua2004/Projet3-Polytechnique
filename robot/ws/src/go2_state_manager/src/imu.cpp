// Copyright 2026 INF3995-102
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::imu_callback(const sensor_msgs::msg::Imu::SharedPtr message)
{
  update_slope(*message);
  const rclcpp::Time stamp(message->header.stamp, RCL_ROS_TIME);
  if (const auto tilt = fall_detector_.update(message->orientation, stamp.nanoseconds())) {
    report_fall(*tilt);
  }
}

}  // namespace go2_state_manager

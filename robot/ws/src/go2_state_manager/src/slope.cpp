// Copyright 2026 INF3995-102
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::update_slope(const sensor_msgs::msg::Imu & message)
{
  const rclcpp::Time stamp(message.header.stamp, RCL_ROS_TIME);
  slope_detector_.update(up_in_body(message.orientation), base_->velocity(), stamp.seconds());
}

}  // namespace go2_state_manager

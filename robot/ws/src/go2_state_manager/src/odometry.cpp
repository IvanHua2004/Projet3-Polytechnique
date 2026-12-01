// Copyright 2026 INF3995-102
#include "go2_state_manager/pose_math.hpp"
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
{
  base_->update(
    *message,
    state_machine_.is(RobotState::EXPLORING) || state_machine_.is(RobotState::RETURNING));

  if (!home_tracker_.has_home_pose()) {
    record_initial_pose(*message);
  }

  // Check if robot has returned to starting point (within tolerance) and stopped
  if (state_machine_.is(RobotState::RETURNING) && base_->navigation_active() &&
    !base_->moving() && rth_arrived())
  {
    complete_return_home();
  }
}

void StateManager::record_initial_pose(const nav_msgs::msg::Odometry & message)
{
  home_tracker_.record_initial_odom(message.pose.pose, message.header.frame_id);
  const auto & home = home_tracker_.home_pose();
  RCLCPP_INFO(
    get_logger(), "Recorded initial pose: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    home.position.x, home.position.y, home.position.z, home_tracker_.frame_id().c_str());
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
{
  base_->update(
    *message,
    state_machine_.is(RobotState::EXPLORING) || state_machine_.is(RobotState::RETURNING));

  if (!home_tracker_.has_home_pose()) {
    return_home_->record_initial_pose(*message);
  }
  return_home_->check_arrival();
}

}  // namespace go2_state_manager

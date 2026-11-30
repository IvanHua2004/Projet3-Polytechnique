// Copyright 2026 INF3995-102
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::imu_callback(const sensor_msgs::msg::Imu::SharedPtr message)
{
  update_slope(*message);
  detect_fall(*message);
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "go2_msgs/msg/robot_state.hpp"
#include "go2_state_manager/internals.hpp"
#include "rclcpp/logger.hpp"

namespace go2_state_manager
{

class StateMachine
{
public:
  using LeaveCallback = std::function<void(uint8_t state, const std::string & reason)>;
  using ChangedCallback = std::function<void()>;

  explicit StateMachine(rclcpp::Logger logger);

  void set_callbacks(LeaveCallback on_leave, ChangedCallback on_changed);

  uint8_t state() const;
  bool is(uint8_t state) const;
  const std::string & error_reason() const;
  void transition_to(uint8_t next_state, const std::string & reason = "");

STATE_MANAGER_INTERNALS:
  rclcpp::Logger logger_;
  LeaveCallback on_leave_;
  ChangedCallback on_changed_;
  uint8_t state_{go2_msgs::msg::RobotState::IDLE};
  std::string error_reason_;
};

}  // namespace go2_state_manager

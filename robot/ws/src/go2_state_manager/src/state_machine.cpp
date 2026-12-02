// Copyright 2026 INF3995-102
#include "go2_state_manager/state_machine.hpp"

#include <string>
#include <utility>

#include "go2_state_manager/ros_types.hpp"
#include "rclcpp/logging.hpp"

namespace go2_state_manager
{

StateMachine::StateMachine(rclcpp::Logger logger)
: logger_(std::move(logger))
{
}

void StateMachine::set_callbacks(LeaveCallback on_leave, ChangedCallback on_changed)
{
  on_leave_ = std::move(on_leave);
  on_changed_ = std::move(on_changed);
}

uint8_t StateMachine::state() const
{
  return state_;
}

bool StateMachine::is(uint8_t state) const
{
  return state_ == state;
}

const std::string & StateMachine::error_reason() const
{
  return error_reason_;
}

void StateMachine::transition_to(uint8_t next_state, const std::string & reason)
{
  if (state_ == next_state) {
    return;
  }

  if (on_leave_) {
    on_leave_(state_, reason);
  }

  error_reason_ = next_state == RobotState::ERROR ? reason : "";
  if (next_state == RobotState::ERROR) {
    RCLCPP_ERROR(
      logger_, "State transition: %u -> %u (reason: %s)",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
  } else if (!reason.empty()) {
    RCLCPP_INFO(
      logger_, "State transition: %u -> %u (reason: %s)",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state), reason.c_str());
  } else {
    RCLCPP_INFO(
      logger_, "State transition: %u -> %u",
      static_cast<unsigned>(state_), static_cast<unsigned>(next_state));
  }
  state_ = next_state;
  if (on_changed_) {
    on_changed_();
  }
}

}  // namespace go2_state_manager

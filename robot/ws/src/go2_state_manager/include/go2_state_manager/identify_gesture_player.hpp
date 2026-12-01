// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>

#include "go2_state_manager/identify_gesture.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/robot_base.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "go2_state_manager/state_machine.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

class IdentifyGesturePlayer
{
public:
  IdentifyGesturePlayer(
    rclcpp::Node & node, StateMachine & state_machine, RobotBase & base,
    const IdentifyGesture & gesture);

  bool start();
  void stop(uint8_t next_state = RobotState::IDLE);

STATE_MANAGER_INTERNALS:
  void play();

  rclcpp::Node & node_;
  StateMachine & state_machine_;
  RobotBase & base_;
  IdentifyGesture gesture_;
  uint8_t previous_state_{RobotState::IDLE};
  std::chrono::steady_clock::time_point started_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>

#include "go2_state_manager/internals.hpp"
#include "rclcpp/rclcpp.hpp"
#include "slam_toolbox/srv/pause.hpp"

namespace go2_state_manager
{

// A patrol goes over ground already mapped: SLAM takes no new scan while one runs. The lidar
// itself stays on, Nav2 and the odometry need it.
class MappingPauser
{
public:
  MappingPauser(rclcpp::Node & node, std::function<bool()> should_pause);

  void sync();

STATE_MANAGER_INTERNALS:
  uint64_t begin_request();
  void toggle();

  rclcpp::Node & node_;
  std::function<bool()> should_pause_;
  // As last read from slam_toolbox; empty while that is not known.
  std::optional<bool> paused_;
  bool request_pending_{false};
  std::chrono::steady_clock::time_point request_sent_;
  // Only the latest request's answer counts.
  uint64_t request_sequence_{0};
  rclcpp::Client<slam_toolbox::srv::Pause>::SharedPtr pause_client_;
  rclcpp::AsyncParametersClient::SharedPtr slam_parameters_;
};

}  // namespace go2_state_manager

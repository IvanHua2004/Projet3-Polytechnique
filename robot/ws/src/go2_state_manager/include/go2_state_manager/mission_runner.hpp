// Copyright 2026 INF3995-102
#pragma once

#include <functional>
#include <map>
#include <string>

#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_state_manager/internals.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

class MissionRunner
{
public:
  using ResultCallback = std::function<void(bool success, const std::string & message)>;

  MissionRunner(rclcpp::Node & node, std::string robot_id);

  bool pending() const;
  // Waits for the behaviour's start service to come up.
  bool can_start(const std::string & algorithm_id);
  void begin(const std::string & algorithm_id);
  void request_start(const std::string & algorithm_id, ResultCallback on_result);
  bool stop(ResultCallback on_result);
  // False when there is no behaviour to stop, or none answering.
  bool stop_active(std::function<void()> on_stopped = nullptr);
  // The behaviour ended by itself.
  void clear();

STATE_MANAGER_INTERNALS:
  struct Clients
  {
    rclcpp::Client<go2_msgs::srv::StartExploration>::SharedPtr start;
    rclcpp::Client<go2_msgs::srv::StopExploration>::SharedPtr stop;
  };

  std::string robot_id_;
  std::map<std::string, Clients> clients_;
  std::string active_algorithm_;
  bool start_pending_{false};
  bool stop_pending_{false};
};

}  // namespace go2_state_manager

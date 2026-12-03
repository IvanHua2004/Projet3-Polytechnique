// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "go2_state_manager/internals.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_state_manager
{

// Starts again the bringup a Nav2 lifecycle manager aborted, a limited number of times.
class LifecycleRestarter
{
public:
  struct Config
  {
    std::string label;
    std::string manager;
    double delay;
    int limit;
  };

  LifecycleRestarter(rclcpp::Node & node, Config config);

  // The manager answered that its nodes are not active.
  void on_inactive();
  // A restart is under way; one that outlived NAV2_RESTART_TIMEOUT is dropped.
  bool busy();

STATE_MANAGER_INTERNALS:
  struct NodeClients
  {
    rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr get_state;
    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state;
  };

  void restart();
  void reset_nodes(const std::vector<std::string> & names, std::uint64_t attempt);
  void reset_node(const std::string & name, std::uint64_t attempt);
  void change_state(const std::string & name, std::uint8_t transition, std::uint64_t attempt);
  void node_reset(std::uint64_t attempt);
  void send_startup(std::uint64_t attempt);

  rclcpp::Node & node_;
  Config config_;
  int restarts_{0};
  bool pending_{false};
  bool gave_up_{false};
  std::uint64_t attempt_{0};
  std::size_t nodes_left_{0};
  std::chrono::steady_clock::time_point restart_sent_;
  std::optional<std::chrono::steady_clock::time_point> inactive_since_;
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr manage_client_;
  rclcpp::AsyncParametersClient::SharedPtr parameters_client_;
  std::map<std::string, NodeClients> node_clients_;
  std::vector<std::string> waiting_for_;
  std::chrono::steady_clock::time_point discovery_started_;
  rclcpp::TimerBase::SharedPtr discovery_timer_;
};

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <optional>
#include <string>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace go2_state_manager
{

class ReadinessMonitor
{
public:
  struct Config
  {
    bool wait_for_nav2{defaults::WAIT_FOR_NAV2};
    double service_grace{defaults::NAV2_SERVICE_GRACE_SEC};
    double restart_delay{defaults::NAV2_RESTART_DELAY_SEC};
    int restart_limit{defaults::NAV2_RESTART_LIMIT};
    std::string wait_for_controller{defaults::WAIT_FOR_CONTROLLER};
  };

  ReadinessMonitor(rclcpp::Node & node, NavClient nav_client, Config config);

  bool ready() const;
  bool nav2_server_ready() const;

STATE_MANAGER_INTERNALS:
  void check_nav2_active();
  void restart_nav2_if_still_inactive();
  void check_controller_active();

  rclcpp::Node & node_;
  NavClient nav_client_;
  Config config_;
  bool nav2_active_{false};
  bool nav2_check_pending_{false};
  std::chrono::steady_clock::time_point nav2_check_sent_;
  std::chrono::steady_clock::time_point nav2_wait_started_;
  int nav2_restarts_{0};
  bool nav2_restart_pending_{false};
  bool nav2_gave_up_{false};
  std::chrono::steady_clock::time_point nav2_restart_sent_;
  std::optional<std::chrono::steady_clock::time_point> nav2_inactive_since_;
  bool controller_active_{false};
  bool controller_check_pending_{false};
  std::chrono::steady_clock::time_point controller_check_sent_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_active_client_;
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr nav2_manage_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
  rclcpp::TimerBase::SharedPtr nav2_timer_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
};

}  // namespace go2_state_manager

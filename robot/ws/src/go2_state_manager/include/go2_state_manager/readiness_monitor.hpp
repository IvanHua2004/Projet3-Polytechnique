// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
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
    double slam_stuck_delay{defaults::SLAM_STUCK_SEC};
    std::string wait_for_controller{defaults::WAIT_FOR_CONTROLLER};
  };

  ReadinessMonitor(rclcpp::Node & node, NavClient nav_client, Config config);

  bool ready() const;
  bool nav2_server_ready() const;

STATE_MANAGER_INTERNALS:
  void check_nav2_active();
  void restart_nav2_if_still_inactive();
  void check_controller_active();
  void check_slam_state();
  void unstick_slam(std::uint8_t state);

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
  bool slam_request_pending_{false};
  std::chrono::steady_clock::time_point slam_request_sent_;
  // The state SLAM was last found stuck in, and since when.
  std::uint8_t slam_stuck_state_{0};
  std::optional<std::chrono::steady_clock::time_point> slam_stuck_since_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_active_client_;
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr nav2_manage_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr slam_get_state_client_;
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr slam_change_state_client_;
  rclcpp::TimerBase::SharedPtr nav2_timer_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::TimerBase::SharedPtr slam_timer_;
};

}  // namespace go2_state_manager

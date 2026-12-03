// Copyright 2026 INF3995-102
#include "go2_state_manager/readiness_monitor.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>

#include "go2_state_manager/constants.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

namespace go2_state_manager
{

ReadinessMonitor::ReadinessMonitor(rclcpp::Node & node, NavClient nav_client, Config config)
: node_(node), nav_client_(std::move(nav_client)), config_(std::move(config))
{
  if (config_.wait_for_nav2) {
    nav2_active_client_ = node_.create_client<std_srvs::srv::Trigger>(services::NAV2_IS_ACTIVE);
    nav2_manage_client_ =
      node_.create_client<nav2_msgs::srv::ManageLifecycleNodes>(services::NAV2_MANAGE_NODES);
    nav2_wait_started_ = std::chrono::steady_clock::now();
    nav2_timer_ = node_.create_wall_timer(
      timing::NAV2_CHECK_PERIOD, std::bind(&ReadinessMonitor::check_nav2_active, this));
    // Nav2 needs SLAM's map to come up. Where AMCL gives the map instead, no slam_toolbox
    // answers and this check never does anything.
    slam_get_state_client_ =
      node_.create_client<lifecycle_msgs::srv::GetState>(services::SLAM_GET_STATE);
    slam_change_state_client_ =
      node_.create_client<lifecycle_msgs::srv::ChangeState>(services::SLAM_CHANGE_STATE);
    slam_timer_ = node_.create_wall_timer(
      timing::SLAM_CHECK_PERIOD, std::bind(&ReadinessMonitor::check_slam_state, this));
  }
  if (!config_.wait_for_controller.empty()) {
    list_controllers_client_ = node_.create_client<controller_manager_msgs::srv::ListControllers>(
      services::LIST_CONTROLLERS);
    controller_timer_ = node_.create_wall_timer(
      timing::CONTROLLER_CHECK_PERIOD, std::bind(&ReadinessMonitor::check_controller_active, this));
  }
}

bool ReadinessMonitor::nav2_server_ready() const
{
  return nav_client_ && nav_client_->action_server_is_ready();
}

bool ReadinessMonitor::ready() const
{
  return (!config_.wait_for_nav2 || nav2_active_) &&
         (config_.wait_for_controller.empty() || controller_active_);
}

void ReadinessMonitor::check_controller_active()
{
  if (controller_check_pending_ &&
    std::chrono::steady_clock::now() - controller_check_sent_ > timing::CONTROLLER_CHECK_TIMEOUT)
  {
    list_controllers_client_->prune_pending_requests();
    controller_check_pending_ = false;
  }
  if (controller_active_ || controller_check_pending_ ||
    !list_controllers_client_->service_is_ready())
  {
    return;
  }
  controller_check_pending_ = true;
  controller_check_sent_ = std::chrono::steady_clock::now();
  list_controllers_client_->async_send_request(
    std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(),
    [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
      controller_check_pending_ = false;
      for (const auto & controller : future.get()->controller) {
        if (controller.name == config_.wait_for_controller && controller.state == "active") {
          controller_active_ = true;
          controller_timer_->cancel();
          RCLCPP_INFO(node_.get_logger(), "%s is active", config_.wait_for_controller.c_str());
          return;
        }
      }
    });
}

void ReadinessMonitor::check_nav2_active()
{
  // Nav2's NavigateToPose server is up from its configure on, a few seconds before Nav2 takes
  // goals: one sent then is refused. The lifecycle manager's is_active says when, answering once
  // its bringup is over. Only where none has come up after nav2_service_grace does the action
  // server alone do.
  if (!nav2_active_ && !nav2_active_client_->service_is_ready()) {
    if (nav2_server_ready() &&
      std::chrono::steady_clock::now() - nav2_wait_started_ >
      std::chrono::duration<double>(config_.service_grace))
    {
      nav2_active_ = true;
      nav2_timer_->cancel();
      RCLCPP_WARN(
        node_.get_logger(),
          "No Nav2 lifecycle manager came up within %.0f s; its action server is up, "
        "the robot is taken as ready", config_.service_grace);
    }
    return;
  }
  if (nav2_restart_pending_) {
    if (std::chrono::steady_clock::now() - nav2_restart_sent_ < timing::NAV2_RESTART_TIMEOUT) {
      return;
    }
    nav2_manage_client_->prune_pending_requests();
    nav2_restart_pending_ = false;
  }
  if (nav2_check_pending_ &&
    std::chrono::steady_clock::now() - nav2_check_sent_ > timing::NAV2_CHECK_TIMEOUT)
  {
    nav2_active_client_->prune_pending_requests();
    nav2_check_pending_ = false;
  }
  if (nav2_active_ || nav2_check_pending_ || !nav2_active_client_->service_is_ready()) {
    return;
  }
  nav2_check_pending_ = true;
  nav2_check_sent_ = std::chrono::steady_clock::now();
  nav2_active_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      nav2_check_pending_ = false;
      if (future.get()->success) {
        nav2_active_ = true;
        nav2_timer_->cancel();
        RCLCPP_INFO(node_.get_logger(), "Nav2 is active, the robot is ready");
      } else {
        restart_nav2_if_still_inactive();
      }
    });
}

void ReadinessMonitor::restart_nav2_if_still_inactive()
{
  const auto now = std::chrono::steady_clock::now();
  if (!nav2_inactive_since_) {
    nav2_inactive_since_ = now;
    return;
  }
  if (now - *nav2_inactive_since_ < std::chrono::duration<double>(config_.restart_delay) ||
    nav2_gave_up_ || !nav2_manage_client_->service_is_ready())
  {
    return;
  }
  if (nav2_restarts_ >= config_.restart_limit) {
    nav2_gave_up_ = true;
    RCLCPP_ERROR(
      node_.get_logger(), "Nav2 is still inactive after %d restarts, the robot stays not ready",
      nav2_restarts_);
    return;
  }
  ++nav2_restarts_;
  nav2_restart_pending_ = true;
  nav2_restart_sent_ = now;
  nav2_inactive_since_.reset();
  RCLCPP_WARN(
    node_.get_logger(), "Nav2 aborted its bringup, starting it again (%d/%d)", nav2_restarts_,
    config_.restart_limit);
  // Not RESET first: it gives up on a node that the aborted bringup had not configured yet.
  auto request = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
  request->command = nav2_msgs::srv::ManageLifecycleNodes::Request::STARTUP;
  nav2_manage_client_->async_send_request(
    request, [this](rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedFuture) {
      nav2_restart_pending_ = false;
    });
}

void ReadinessMonitor::check_slam_state()
{
  if (slam_request_pending_ &&
    std::chrono::steady_clock::now() - slam_request_sent_ > timing::SLAM_REQUEST_TIMEOUT)
  {
    slam_get_state_client_->prune_pending_requests();
    slam_change_state_client_->prune_pending_requests();
    slam_request_pending_ = false;
  }
  // An active Nav2 has had its map, so SLAM came up.
  if (nav2_active_) {
    slam_timer_->cancel();
    return;
  }
  if (slam_request_pending_ || !slam_get_state_client_->service_is_ready()) {
    return;
  }
  slam_request_pending_ = true;
  slam_request_sent_ = std::chrono::steady_clock::now();
  slam_get_state_client_->async_send_request(
    std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
    [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
      slam_request_pending_ = false;
      unstick_slam(future.get()->current_state.id);
    });
}

void ReadinessMonitor::unstick_slam(std::uint8_t state)
{
  using lifecycle_msgs::msg::State;
  using lifecycle_msgs::msg::Transition;
  if (state == State::PRIMARY_STATE_ACTIVE) {
    slam_timer_->cancel();
    return;
  }
  // SLAM's lifecycle manager gives up on its whole bringup when one get_state answer comes
  // late, as it does on a loaded machine, and leaves slam_toolbox where it was: then there is no
  // map, Nav2's planner waits for one, and the robot stays NOT_READY. Nothing else ever turns
  // SLAM off, so one stuck past the delay is taken the rest of the way here. Should the manager
  // be only slow, one of the two transitions is refused and the next check sees where it went.
  if (state != State::PRIMARY_STATE_UNCONFIGURED && state != State::PRIMARY_STATE_INACTIVE) {
    slam_stuck_since_.reset();
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!slam_stuck_since_ || slam_stuck_state_ != state) {
    slam_stuck_state_ = state;
    slam_stuck_since_ = now;
    return;
  }
  if (now - *slam_stuck_since_ < std::chrono::duration<double>(config_.slam_stuck_delay) ||
    !slam_change_state_client_->service_is_ready())
  {
    return;
  }
  slam_stuck_since_.reset();
  const bool unconfigured = state == State::PRIMARY_STATE_UNCONFIGURED;
  RCLCPP_WARN(
    node_.get_logger(), "SLAM is still %s after %.0f s, its bringup was aborted: %s it",
    unconfigured ? "unconfigured" : "inactive", config_.slam_stuck_delay,
    unconfigured ? "configuring" : "activating");
  auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  request->transition.id =
    unconfigured ? Transition::TRANSITION_CONFIGURE : Transition::TRANSITION_ACTIVATE;
  slam_request_pending_ = true;
  slam_request_sent_ = now;
  slam_change_state_client_->async_send_request(
    request, [this](rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture future) {
      slam_request_pending_ = false;
      if (!future.get()->success) {
        RCLCPP_WARN(node_.get_logger(), "SLAM refused the transition, checking it again");
      }
    });
}

}  // namespace go2_state_manager

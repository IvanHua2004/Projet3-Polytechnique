// Copyright 2026 INF3995-102
#include "go2_state_manager/readiness_monitor.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>

#include "go2_state_manager/constants.hpp"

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

}  // namespace go2_state_manager

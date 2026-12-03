// Copyright 2026 INF3995-102
#include "go2_state_manager/readiness_monitor.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

ReadinessMonitor::ReadinessMonitor(rclcpp::Node & node, NavClient nav_client, Config config)
: node_(node), nav_client_(std::move(nav_client)), config_(std::move(config))
{
  if (config_.wait_for_nav2) {
    nav2_restarter_.emplace(
      node_, LifecycleRestarter::Config{"Nav2", lifecycle_managers::NAV2, config_.restart_delay,
        config_.restart_limit});
    slam_restarter_.emplace(
      node_, LifecycleRestarter::Config{"SLAM", lifecycle_managers::SLAM, config_.restart_delay,
        config_.restart_limit});
    nav2_active_client_ = node_.create_client<std_srvs::srv::Trigger>(
      std::string(lifecycle_managers::NAV2) + "/is_active");
    nav2_wait_started_ = std::chrono::steady_clock::now();
    nav2_timer_ = node_.create_wall_timer(
      timing::NAV2_CHECK_PERIOD, std::bind(&ReadinessMonitor::check_nav2_active, this));
    // Where SLAM runs, its Nav2 cannot come up before it does. Without a SLAM lifecycle manager
    // (localization on a saved map) this check never finds one to ask.
    slam_active_client_ = node_.create_client<std_srvs::srv::Trigger>(
      std::string(lifecycle_managers::SLAM) + "/is_active");
    slam_timer_ = node_.create_wall_timer(
      timing::NAV2_CHECK_PERIOD, std::bind(&ReadinessMonitor::check_slam_active, this));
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
  if (nav2_restarter_->busy()) {
    return;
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
        nav2_restarter_->on_inactive();
      }
    });
}

void ReadinessMonitor::check_slam_active()
{
  if (slam_restarter_->busy()) {
    return;
  }
  if (slam_check_pending_ &&
    std::chrono::steady_clock::now() - slam_check_sent_ > timing::NAV2_CHECK_TIMEOUT)
  {
    slam_active_client_->prune_pending_requests();
    slam_check_pending_ = false;
  }
  if (slam_active_ || slam_check_pending_ || !slam_active_client_->service_is_ready()) {
    return;
  }
  slam_check_pending_ = true;
  slam_check_sent_ = std::chrono::steady_clock::now();
  slam_active_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      slam_check_pending_ = false;
      if (future.get()->success) {
        slam_active_ = true;
        slam_timer_->cancel();
      } else {
        slam_restarter_->on_inactive();
      }
    });
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#include "go2_state_manager/lifecycle_restarter.hpp"

#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "go2_state_manager/constants.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

namespace go2_state_manager
{

using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;

LifecycleRestarter::LifecycleRestarter(rclcpp::Node & node, Config config)
: node_(node), config_(std::move(config))
{
  manage_client_ = node_.create_client<ManageLifecycleNodes>(config_.manager + "/manage_nodes");
  parameters_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
    node_.get_node_base_interface(), node_.get_node_topics_interface(),
    node_.get_node_graph_interface(), node_.get_node_services_interface(), config_.manager);
}

bool LifecycleRestarter::busy()
{
  if (pending_ &&
    std::chrono::steady_clock::now() - restart_sent_ >= timing::NAV2_RESTART_TIMEOUT)
  {
    manage_client_->prune_pending_requests();
    pending_ = false;
    ++attempt_;
  }
  return pending_;
}

void LifecycleRestarter::on_inactive()
{
  const auto now = std::chrono::steady_clock::now();
  if (!inactive_since_) {
    inactive_since_ = now;
    return;
  }
  if (now - *inactive_since_ < std::chrono::duration<double>(config_.delay) ||
    gave_up_ || pending_ || !manage_client_->service_is_ready())
  {
    return;
  }
  if (restarts_ >= config_.limit) {
    gave_up_ = true;
    RCLCPP_ERROR(
      node_.get_logger(), "%s is still inactive after %d restarts, the robot stays not ready",
      config_.label.c_str(), restarts_);
    return;
  }
  ++restarts_;
  pending_ = true;
  restart_sent_ = now;
  inactive_since_.reset();
  RCLCPP_WARN(
    node_.get_logger(), "%s aborted its bringup, starting it again (%d/%d)",
    config_.label.c_str(), restarts_, config_.limit);
  restart();
}

// Jazzy's STARTUP configures every node, and fails on one already configured: the nodes an
// aborted bringup reached are returned to unconfigured first. Not by RESET: it gives up on the
// first node that bringup had not configured yet.
void LifecycleRestarter::restart()
{
  const auto attempt = ++attempt_;
  if (!parameters_client_->service_is_ready()) {
    send_startup(attempt);
    return;
  }
  parameters_client_->get_parameters(
    {"node_names"},
    [this, attempt](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      if (attempt != attempt_) {
        return;
      }
      const auto parameters = future.get();
      if (parameters.empty() ||
      parameters.front().get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
      {
        send_startup(attempt);
        return;
      }
      reset_nodes(parameters.front().as_string_array(), attempt);
    });
}

void LifecycleRestarter::reset_nodes(
  const std::vector<std::string> & names, std::uint64_t attempt)
{
  for (const auto & name : names) {
    if (node_clients_.count(name) == 0) {
      node_clients_[name] = {
        node_.create_client<lifecycle_msgs::srv::GetState>(name + "/get_state"),
        node_.create_client<lifecycle_msgs::srv::ChangeState>(name + "/change_state")};
    }
  }
  waiting_for_ = names;
  discovery_started_ = std::chrono::steady_clock::now();
  discovery_timer_ = node_.create_wall_timer(
    timing::LIFECYCLE_DISCOVERY_PERIOD, [this, attempt]() {
      if (attempt != attempt_) {
        discovery_timer_->cancel();
        return;
      }
      bool discovered = true;
      for (const auto & name : waiting_for_) {
        const auto & clients = node_clients_.at(name);
        discovered = discovered && clients.get_state->service_is_ready() &&
        clients.change_state->service_is_ready();
      }
      if (!discovered &&
      std::chrono::steady_clock::now() - discovery_started_ < timing::LIFECYCLE_DISCOVERY_TIMEOUT)
      {
        return;
      }
      discovery_timer_->cancel();
      nodes_left_ = waiting_for_.size() + 1;
      for (const auto & name : waiting_for_) {
        reset_node(name, attempt);
      }
      node_reset(attempt);
    });
}

void LifecycleRestarter::reset_node(const std::string & name, std::uint64_t attempt)
{
  const auto & clients = node_clients_.at(name);
  if (!clients.get_state->service_is_ready() || !clients.change_state->service_is_ready()) {
    RCLCPP_WARN(
      node_.get_logger(), "%s: %s has no lifecycle services, left as it is",
      config_.label.c_str(), name.c_str());
    node_reset(attempt);
    return;
  }
  clients.get_state->async_send_request(
    std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
    [this, name, attempt](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
      if (attempt != attempt_) {
        return;
      }
      switch (future.get()->current_state.id) {
        case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
          change_state(name, lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE, attempt);
          break;
        case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
          change_state(name, lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP, attempt);
          break;
        default:
          node_reset(attempt);
      }
    });
}

void LifecycleRestarter::change_state(
  const std::string & name, std::uint8_t transition, std::uint64_t attempt)
{
  auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  request->transition.id = transition;
  node_clients_.at(name).change_state->async_send_request(
    request,
    [this, name, transition, attempt](
      rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture future) {
      if (attempt != attempt_) {
        return;
      }
      if (future.get()->success &&
      transition == lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE)
      {
        change_state(name, lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP, attempt);
        return;
      }
      node_reset(attempt);
    });
}

void LifecycleRestarter::node_reset(std::uint64_t attempt)
{
  if (attempt == attempt_ && --nodes_left_ == 0) {
    send_startup(attempt);
  }
}

void LifecycleRestarter::send_startup(std::uint64_t attempt)
{
  auto request = std::make_shared<ManageLifecycleNodes::Request>();
  request->command = ManageLifecycleNodes::Request::STARTUP;
  manage_client_->async_send_request(
    request, [this, attempt](rclcpp::Client<ManageLifecycleNodes>::SharedFuture) {
      if (attempt == attempt_) {
        pending_ = false;
      }
    });
}

}  // namespace go2_state_manager

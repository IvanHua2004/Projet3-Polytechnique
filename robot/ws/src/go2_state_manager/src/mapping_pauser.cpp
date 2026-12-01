// Copyright 2026 INF3995-102
#include "go2_state_manager/mapping_pauser.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

MappingPauser::MappingPauser(rclcpp::Node & node, std::function<bool()> should_pause)
: node_(node),
  should_pause_(std::move(should_pause)),
  pause_client_(node.create_client<slam_toolbox::srv::Pause>(services::PAUSE_MAPPING)),
  slam_parameters_(std::make_shared<rclcpp::AsyncParametersClient>(&node, SLAM_NODE))
{
}

void MappingPauser::sync()
{
  // No SLAM (AMCL on a saved map), or one restarting: what was known of it no longer holds.
  if (!pause_client_->service_is_ready() || !slam_parameters_->service_is_ready()) {
    paused_.reset();
    return;
  }
  if (request_pending_ &&
    std::chrono::steady_clock::now() - request_sent_ > timing::MAPPING_REQUEST_TIMEOUT)
  {
    pause_client_->prune_pending_requests();
    request_pending_ = false;
  }
  if (request_pending_ || paused_ == should_pause_()) {
    return;
  }
  // slam_toolbox's service is a toggle: its parameter says which way it would go.
  paused_.reset();
  const uint64_t sequence = begin_request();
  slam_parameters_->get_parameters(
    {SLAM_PAUSED_PARAMETER},
    [this, sequence](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      if (sequence != request_sequence_) {
        return;
      }
      request_pending_ = false;
      const auto parameters = future.get();
      if (parameters.empty() ||
      parameters.front().get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
      {
        return;
      }
      const bool paused = parameters.front().as_bool();
      if (paused == should_pause_()) {
        paused_ = paused;
        RCLCPP_INFO(node_.get_logger(), "Mapping is %s", paused ? "paused" : "on");
      } else {
        toggle();
      }
    });
}

uint64_t MappingPauser::begin_request()
{
  request_pending_ = true;
  request_sent_ = std::chrono::steady_clock::now();
  return ++request_sequence_;
}

void MappingPauser::toggle()
{
  const uint64_t sequence = begin_request();
  pause_client_->async_send_request(
    std::make_shared<slam_toolbox::srv::Pause::Request>(),
    [this, sequence](rclcpp::Client<slam_toolbox::srv::Pause>::SharedFuture) {
      if (sequence == request_sequence_) {
        request_pending_ = false;
      }
    });
}

}  // namespace go2_state_manager

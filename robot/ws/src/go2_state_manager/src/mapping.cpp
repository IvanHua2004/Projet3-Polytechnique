// Copyright 2026 INF3995-102
#include <memory>
#include <vector>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::patrolling() const
{
  return state_machine_.is(RobotState::NAVIGATING) && patrol_ &&
         trajectory_status_ == TrajectoryStatus::RUNNING;
}

void StateManager::sync_mapping()
{
  // No SLAM (AMCL on a saved map), or one restarting: what was known of it no longer holds.
  if (!pause_mapping_client_->service_is_ready() || !slam_parameters_->service_is_ready()) {
    mapping_paused_.reset();
    return;
  }
  if (mapping_request_pending_ &&
    std::chrono::steady_clock::now() - mapping_request_sent_ > timing::MAPPING_REQUEST_TIMEOUT)
  {
    pause_mapping_client_->prune_pending_requests();
    mapping_request_pending_ = false;
  }
  if (mapping_request_pending_ || mapping_paused_ == patrolling()) {
    return;
  }
  // slam_toolbox's service is a toggle: its parameter says which way it would go.
  mapping_paused_.reset();
  const uint64_t sequence = begin_mapping_request();
  slam_parameters_->get_parameters(
    {SLAM_PAUSED_PARAMETER},
    [this, sequence](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      if (sequence != mapping_request_sequence_) {
        return;
      }
      mapping_request_pending_ = false;
      const auto parameters = future.get();
      if (parameters.empty() ||
      parameters.front().get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
      {
        return;
      }
      const bool paused = parameters.front().as_bool();
      if (paused == patrolling()) {
        mapping_paused_ = paused;
        RCLCPP_INFO(get_logger(), "Mapping is %s", paused ? "paused" : "on");
      } else {
        toggle_mapping();
      }
    });
}

uint64_t StateManager::begin_mapping_request()
{
  mapping_request_pending_ = true;
  mapping_request_sent_ = std::chrono::steady_clock::now();
  return ++mapping_request_sequence_;
}

void StateManager::toggle_mapping()
{
  const uint64_t sequence = begin_mapping_request();
  pause_mapping_client_->async_send_request(
    std::make_shared<slam_toolbox::srv::Pause::Request>(),
    [this, sequence](rclcpp::Client<slam_toolbox::srv::Pause>::SharedFuture) {
      if (sequence == mapping_request_sequence_) {
        mapping_request_pending_ = false;
      }
    });
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#include "go2_state_manager/mission_runner.hpp"

#include <memory>
#include <string>
#include <utility>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

MissionRunner::MissionRunner(rclcpp::Node & node, std::string robot_id)
: robot_id_(std::move(robot_id))
{
  for (const auto & [algorithm_id, definition] : BEHAVIORS) {
    auto & clients = clients_[algorithm_id];
    clients.start = node.create_client<go2_msgs::srv::StartExploration>(definition.start_service);
    clients.stop = node.create_client<go2_msgs::srv::StopExploration>(definition.stop_service);
  }
}

bool MissionRunner::pending() const
{
  return start_pending_ || stop_pending_;
}

bool MissionRunner::can_start(const std::string & algorithm_id)
{
  const auto behavior = clients_.find(algorithm_id);
  return behavior != clients_.end() &&
         (behavior->second.start->service_is_ready() ||
         behavior->second.start->wait_for_service(timing::BEHAVIOR_SERVICE_WAIT));
}

void MissionRunner::begin(const std::string & algorithm_id)
{
  active_algorithm_ = algorithm_id;
  start_pending_ = true;
}

void MissionRunner::request_start(const std::string & algorithm_id, ResultCallback on_result)
{
  auto request = std::make_shared<go2_msgs::srv::StartExploration::Request>();
  request->robot_id = robot_id_;
  clients_.at(algorithm_id).start->async_send_request(
    request,
    [this, on_result](rclcpp::Client<go2_msgs::srv::StartExploration>::SharedFuture future) {
      start_pending_ = false;
      const auto response = future.get();
      if (!response->success) {
        active_algorithm_.clear();
      }
      on_result(response->success, response->message);
    });
}

bool MissionRunner::stop(ResultCallback on_result)
{
  const auto behavior = clients_.find(active_algorithm_);
  if (behavior == clients_.end()) {
    return false;
  }
  if (!behavior->second.stop->service_is_ready() &&
    !behavior->second.stop->wait_for_service(timing::BEHAVIOR_SERVICE_WAIT))
  {
    return false;
  }
  auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
  request->robot_id = robot_id_;
  stop_pending_ = true;
  behavior->second.stop->async_send_request(
    request,
    [this, on_result](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture future) {
      stop_pending_ = false;
      const auto response = future.get();
      active_algorithm_.clear();
      on_result(response->success, response->message);
    });
  return true;
}

bool MissionRunner::stop_active(std::function<void()> on_stopped)
{
  if (active_algorithm_.empty()) {
    return false;
  }
  const auto behavior = clients_.find(active_algorithm_);
  active_algorithm_.clear();
  if (behavior == clients_.end() || !behavior->second.stop->service_is_ready()) {
    return false;
  }
  auto request = std::make_shared<go2_msgs::srv::StopExploration::Request>();
  request->robot_id = robot_id_;
  if (on_stopped) {
    behavior->second.stop->async_send_request(
      request,
      [on_stopped](rclcpp::Client<go2_msgs::srv::StopExploration>::SharedFuture) {on_stopped();});
  } else {
    behavior->second.stop->async_send_request(request);
  }
  return true;
}

void MissionRunner::clear()
{
  active_algorithm_.clear();
}

}  // namespace go2_state_manager

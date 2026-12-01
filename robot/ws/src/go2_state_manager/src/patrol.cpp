// Copyright 2026 INF3995-102
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

bool StateManager::patrolling() const
{
  return state_machine_.is(RobotState::NAVIGATING) && patrol_ &&
         trajectory_status_ == TrajectoryStatus::RUNNING;
}

std::string StateManager::patrol_refusal(
  const std::vector<geometry_msgs::msg::Point> & checkpoints) const
{
  if (checkpoints.size() < MIN_PATROL_CHECKPOINTS) {
    return "Une patrouille demande au moins " + std::to_string(MIN_PATROL_CHECKPOINTS) +
           " points de contrôle";
  }
  return trajectory_refusal(checkpoints);
}

bool StateManager::start_patrol(const std::vector<geometry_msgs::msg::Point> & checkpoints)
{
  if (!patrol_refusal(checkpoints).empty()) {
    return false;
  }
  start_trajectory(
    checkpoints, "Patrol of " + std::to_string(checkpoints.size()) + " checkpoint(s)", false, true);
  return true;
}

std::string StateManager::checkpoint_label() const
{
  const std::string index = std::to_string(trajectory_index_ + 1);
  return patrol_ ?
         "point de contrôle " + index + " du tour " + std::to_string(patrol_lap_) :
         "point " + index;
}

void StateManager::arrive_at_checkpoint()
{
  patrol_skipped_ = 0;
  trajectory_abort_count_ = 0;
  base_->stop();
  trajectory_message_ = "Pause au " + checkpoint_label();
  publish_trajectory_status();

  stop_dwell();
  camera_subscription_ = create_subscription<sensor_msgs::msg::Image>(
    topics::CAMERA, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr message) {camera_callback(message);});
  // On the node's clock, the simulation's in Gazebo: the pause lasts its
  // seconds for the robot, and longer for whoever watches a slow simulation.
  dwell_timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(patrol_dwell_),
    [this]() {finish_dwell();});
}

void StateManager::camera_callback(const sensor_msgs::msg::Image::SharedPtr message)
{
  // Keep only the newest: the one sent at the end of the pause is the
  // furthest from the last step.
  last_frame_ = message;
}

void StateManager::finish_dwell()
{
  if (!dwell_timer_) {
    return;
  }
  if (!state_machine_.is(RobotState::NAVIGATING) || !patrol_) {
    stop_dwell();
    return;
  }
  publish_snapshot();
  stop_dwell();
  next_checkpoint();
}

void StateManager::publish_snapshot()
{
  PatrolSnapshot snapshot;
  snapshot.robot_id = robot_id_;
  snapshot.checkpoint = static_cast<uint32_t>(trajectory_index_);
  snapshot.checkpoint_count = static_cast<uint32_t>(trajectory_.size());
  snapshot.lap = patrol_lap_;
  snapshot.position = trajectory_.at(trajectory_index_);
  snapshot.stamp = now();
  snapshot.has_image = static_cast<bool>(last_frame_);
  if (last_frame_) {
    snapshot.image = std::move(*last_frame_);
  } else {
    RCLCPP_WARN(
      get_logger(),
      "No camera image at checkpoint %zu of lap %u; was the camera left out (disable_camera)?",
      trajectory_index_ + 1, patrol_lap_);
  }
  patrol_snapshot_publisher_->publish(snapshot);
}

void StateManager::next_checkpoint()
{
  trajectory_abort_count_ = 0;
  trajectory_step_progress_ = Progress{};
  if (++trajectory_index_ >= trajectory_.size()) {
    trajectory_index_ = 0;
    ++patrol_lap_;
  }
  trajectory_message_ = "En route vers le " + checkpoint_label();
  send_trajectory_goal();
  publish_trajectory_status();
}

void StateManager::stop_dwell()
{
  if (dwell_timer_) {
    dwell_timer_->cancel();
    dwell_timer_.reset();
  }
  camera_subscription_.reset();
  last_frame_.reset();
}

void StateManager::start_patrol_callback(
  const std::shared_ptr<go2_msgs::srv::StartPatrol::Request> request,
  std::shared_ptr<go2_msgs::srv::StartPatrol::Response> response)
{
  if (!valid_robot(request->robot_id)) {
    response->success = false;
    response->message = wrong_robot_message(request->robot_id);
    return;
  }
  response->message = patrol_refusal(request->checkpoints);
  response->success = response->message.empty() && start_patrol(request->checkpoints);
  if (response->success) {
    response->message =
      "Patrouille de " + std::to_string(request->checkpoints.size()) + " point(s) de contrôle";
  }
}

}  // namespace go2_state_manager

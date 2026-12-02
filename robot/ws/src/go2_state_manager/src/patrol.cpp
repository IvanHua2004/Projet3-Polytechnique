// Copyright 2026 INF3995-102
#include "go2_state_manager/patrol.hpp"

#include <string>
#include <utility>
#include <vector>

namespace go2_state_manager
{

Patrol::Patrol(
  rclcpp::Node & node, StateMachine & state_machine, TrajectoryFollower & trajectory,
  const Config & config)
: node_(node),
  state_machine_(state_machine),
  trajectory_(trajectory),
  config_(config),
  snapshot_publisher_(
    node.create_publisher<PatrolSnapshot>(
      "/" + config.robot_id + "/" + topics::PATROL_SNAPSHOT, QUEUE_DEPTH))
{
}

void Patrol::start(const std::vector<geometry_msgs::msg::Point> & checkpoints)
{
  lap_ = 1;
  skipped_ = 0;
  trajectory_.start(
    checkpoints, "Patrol of " + std::to_string(checkpoints.size()) + " checkpoint(s)", false, this);
}

bool Patrol::active() const
{
  return trajectory_.observer() == this;
}

bool Patrol::running() const
{
  return state_machine_.is(RobotState::NAVIGATING) && active() && trajectory_.running();
}

std::string Patrol::label(std::size_t index) const
{
  return "point de contrôle " + std::to_string(index + 1) + " du tour " + std::to_string(lap_);
}

void Patrol::reached()
{
  skipped_ = 0;
  trajectory_.pause();

  stop_dwell();
  camera_subscription_ = node_.create_subscription<sensor_msgs::msg::Image>(
    topics::CAMERA, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr message) {camera_callback(message);});
  // On the node's clock, the simulation's in Gazebo: the pause lasts its
  // seconds for the robot, and longer for whoever watches a slow simulation.
  dwell_timer_ = rclcpp::create_timer(
    &node_, node_.get_clock(), rclcpp::Duration::from_seconds(config_.dwell_seconds),
    [this]() {finish_dwell();});
}

bool Patrol::skip_unreachable(const std::string & message)
{
  // A patrol runs until the operator stops it, so one checkpoint the robot
  // cannot reach, behind an obstacle dropped since, must not end it. It ends
  // only when the robot has given up on every checkpoint in a row.
  if (++skipped_ >= trajectory_.waypoints().size()) {
    return false;
  }
  RCLCPP_WARN(node_.get_logger(), "%s, skipping it", message.c_str());
  next_checkpoint();
  return true;
}

std::string Patrol::gave_up_message() const
{
  return "Aucun point de contrôle de la patrouille n'est accessible";
}

void Patrol::abandoned()
{
  stop_dwell();
}

void Patrol::fill(TrajectoryStatus & status) const
{
  status.patrol = true;
  status.lap = lap_;
}

void Patrol::camera_callback(const sensor_msgs::msg::Image::SharedPtr message)
{
  // Keep only the newest: the one sent at the end of the pause is the
  // furthest from the last step.
  last_frame_ = message;
}

void Patrol::finish_dwell()
{
  if (!dwell_timer_) {
    return;
  }
  if (!state_machine_.is(RobotState::NAVIGATING) || !active()) {
    stop_dwell();
    return;
  }
  publish_snapshot();
  stop_dwell();
  next_checkpoint();
}

void Patrol::publish_snapshot()
{
  PatrolSnapshot snapshot;
  snapshot.robot_id = config_.robot_id;
  snapshot.checkpoint = static_cast<uint32_t>(trajectory_.index());
  snapshot.checkpoint_count = static_cast<uint32_t>(trajectory_.waypoints().size());
  snapshot.lap = lap_;
  snapshot.position = trajectory_.waypoints().at(trajectory_.index());
  snapshot.stamp = node_.now();
  snapshot.has_image = static_cast<bool>(last_frame_);
  if (last_frame_) {
    snapshot.image = std::move(*last_frame_);
  } else {
    RCLCPP_WARN(
      node_.get_logger(),
      "No camera image at checkpoint %zu of lap %u; was the camera left out (disable_camera)?",
      trajectory_.index() + 1, lap_);
  }
  snapshot_publisher_->publish(snapshot);
}

void Patrol::next_checkpoint()
{
  std::size_t next = trajectory_.index() + 1;
  if (next >= trajectory_.waypoints().size()) {
    next = 0;
    ++lap_;
  }
  trajectory_.go_to(next);
}

void Patrol::stop_dwell()
{
  if (dwell_timer_) {
    dwell_timer_->cancel();
    dwell_timer_.reset();
  }
  camera_subscription_.reset();
  last_frame_.reset();
}

}  // namespace go2_state_manager

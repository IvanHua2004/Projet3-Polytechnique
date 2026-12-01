// Copyright 2026 INF3995-102
#include <cmath>

#include "go2_state_manager/pose_math.hpp"
#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::odom_callback(const nav_msgs::msg::Odometry::SharedPtr message)
{
  const auto & position = message->pose.pose.position;
  const double speed = std::hypot(message->twist.twist.linear.x, message->twist.twist.linear.y);
  if (has_odom_ && speed > moving_speed_threshold_ &&
    (state_ == RobotState::EXPLORING || state_ == RobotState::RETURNING))
  {
    const auto & previous = pose_.position;
    mission_distance_ += planar_distance(previous.x, previous.y, position.x, position.y);
  }
  pose_ = message->pose.pose;
  linear_speed_ = speed;
  velocity_ = {message->twist.twist.linear.x, message->twist.twist.linear.y};
  angular_speed_ = std::abs(message->twist.twist.angular.z);
  last_odom_ = get_clock()->now();
  has_odom_ = true;
  if (fallback_service_) {
    fallback_service_->record_odometry(last_odom_);
  }

  if (!home_tracker_.has_home_pose()) {
    record_initial_pose(*message);
  }

  // Check if robot has returned to starting point (within tolerance) and stopped
  if (state_ == RobotState::RETURNING && navigation_active_) {
    const bool stopped = linear_speed_ <= moving_speed_threshold_ &&
      angular_speed_ <= moving_speed_threshold_;
    if (stopped && rth_arrived()) {
      complete_return_home();
    }
  }
}

void StateManager::record_initial_pose(const nav_msgs::msg::Odometry & message)
{
  home_tracker_.record_initial_odom(message.pose.pose, message.header.frame_id);
  const auto & home = home_tracker_.home_pose();
  RCLCPP_INFO(
    get_logger(), "Recorded initial pose: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    home.position.x, home.position.y, home.position.z, home_tracker_.frame_id().c_str());
}

}  // namespace go2_state_manager

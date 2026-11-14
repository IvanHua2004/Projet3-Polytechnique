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
  angular_speed_ = std::abs(message->twist.twist.angular.z);
  last_odom_ = get_clock()->now();
  has_odom_ = true;

  if (!has_initial_pose_) {
    record_initial_pose(*message);
  }

  if (tilted_beyond(message->pose.pose.orientation, MAX_TILT_RAD)) {
    transition_to(RobotState::ERROR, "Robot fell over (tilt > 60 deg)");
    return;
  }

  // Check if robot has returned to starting point (within tolerance) and stopped
  if (state_ == RobotState::RETURNING && navigation_active_) {
    const bool stopped = linear_speed_ <= moving_speed_threshold_ &&
      angular_speed_ <= moving_speed_threshold_;
    if (distance_to_home() <= home_tolerance_ && stopped) {
      complete_return_home();
    }
  }
}

void StateManager::record_initial_pose(const nav_msgs::msg::Odometry & message)
{
  initial_odom_pose_ = message.pose.pose;
  if (configured_home_) {
    home_pose_.position.x = configured_home_x_;
    home_pose_.position.y = configured_home_y_;
    home_pose_.position.z = message.pose.pose.position.z;
    home_pose_.orientation = message.pose.pose.orientation;
  } else {
    home_pose_ = message.pose.pose;
  }
  // Do not overwrite home_frame_id_ with local odom frame; keep the global map frame
  if (home_frame_id_.empty() ||
    (!message.header.frame_id.empty() && message.header.frame_id.find("odom") == std::string::npos))
  {
    home_frame_id_ = message.header.frame_id;
  }
  has_initial_pose_ = true;
  RCLCPP_INFO(
    get_logger(), "Recorded initial pose: x=%.2f, y=%.2f, z=%.2f, frame='%s'",
    home_pose_.position.x, home_pose_.position.y, home_pose_.position.z, home_frame_id_.c_str());
}

}  // namespace go2_state_manager

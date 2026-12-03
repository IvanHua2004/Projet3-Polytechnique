// Copyright 2026 INF3995-102
#include "go2_state_manager/robot_base.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "go2_state_manager/pose_math.hpp"
#include "tf2/exceptions.h"

namespace go2_state_manager
{

RobotBase::RobotBase(rclcpp::Node & node, double moving_speed_threshold)
: moving_speed_threshold_(moving_speed_threshold)
{
  std::string frame_prefix = node.get_namespace();
  frame_prefix.erase(0, frame_prefix.find_first_not_of('/'));
  robot_frame_ = frame_prefix.empty() ? "base_footprint" : frame_prefix + "/base_footprint";
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node.get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, &node, true);
  body_pose_publisher_ =
    node.create_publisher<geometry_msgs::msg::Pose>(topics::BODY_POSE, QUEUE_DEPTH);
  cmd_vel_publisher_ =
    node.create_publisher<geometry_msgs::msg::Twist>(topics::CMD_VEL, QUEUE_DEPTH);
}

void RobotBase::update(const nav_msgs::msg::Odometry & message, bool count_distance)
{
  const auto & position = message.pose.pose.position;
  const double speed = std::hypot(message.twist.twist.linear.x, message.twist.twist.linear.y);
  if (has_odom_ && count_distance && speed > moving_speed_threshold_) {
    const auto & previous = pose_.position;
    mission_distance_ += planar_distance(previous.x, previous.y, position.x, position.y);
  }
  pose_ = message.pose.pose;
  linear_speed_ = speed;
  velocity_ = {message.twist.twist.linear.x, message.twist.twist.linear.y};
  angular_speed_ = std::abs(message.twist.twist.angular.z);
  has_odom_ = true;
}

bool RobotBase::has_odom() const
{
  return has_odom_;
}

bool RobotBase::moving() const
{
  // Angular motion counts as movement too: rotations consume more power
  // even when the planar linear velocity is near zero.
  return linear_speed_ > moving_speed_threshold_ || angular_speed_ > moving_speed_threshold_;
}

const geometry_msgs::msg::Pose & RobotBase::pose() const
{
  return pose_;
}

PlanarVector RobotBase::velocity() const
{
  return velocity_;
}

double RobotBase::mission_distance() const
{
  return mission_distance_;
}

void RobotBase::reset_mission_distance()
{
  mission_distance_ = 0.0;
}

const std::string & RobotBase::frame() const
{
  return robot_frame_;
}

const tf2_ros::Buffer & RobotBase::tf_buffer() const
{
  return *tf_buffer_;
}

std::optional<go2_nav::ZonePoint> RobotBase::position_in_map() const
{
  try {
    const auto transform =
      tf_buffer_->lookupTransform(MAP_FRAME, robot_frame_, tf2::TimePointZero).transform;
    return go2_nav::ZonePoint{transform.translation.x, transform.translation.y};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void RobotBase::stop()
{
  cmd_vel_publisher_->publish(geometry_msgs::msg::Twist());

  geometry_msgs::msg::Pose neutral;
  neutral.orientation.w = 1.0;
  publish_body_pose(neutral);
}

void RobotBase::halt()
{
  navigation_active_ = false;
  stop();
}

void RobotBase::publish_body_pose(const geometry_msgs::msg::Pose & pose)
{
  body_pose_publisher_->publish(pose);
}

bool RobotBase::navigation_active() const
{
  return navigation_active_;
}

void RobotBase::set_navigation_active(bool active)
{
  navigation_active_ = active;
}

}  // namespace go2_state_manager

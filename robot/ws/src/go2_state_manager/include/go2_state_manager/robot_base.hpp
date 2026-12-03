// Copyright 2026 INF3995-102
#pragma once

#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "go2_nav/geofence.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/slope_detector.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace go2_state_manager
{

class RobotBase
{
public:
  RobotBase(rclcpp::Node & node, double moving_speed_threshold);

  void update(const nav_msgs::msg::Odometry & message, bool count_distance);
  bool has_odom() const;
  bool moving() const;
  const geometry_msgs::msg::Pose & pose() const;
  PlanarVector velocity() const;
  double mission_distance() const;
  void reset_mission_distance();

  const std::string & frame() const;
  const tf2_ros::Buffer & tf_buffer() const;
  std::optional<go2_nav::ZonePoint> position_in_map() const;

  void stop();
  // Ends the navigation under way, then stops.
  void halt();
  void publish_body_pose(const geometry_msgs::msg::Pose & pose);
  bool navigation_active() const;
  void set_navigation_active(bool active);

STATE_MANAGER_INTERNALS:
  double moving_speed_threshold_{defaults::MOVING_SPEED_THRESHOLD};
  geometry_msgs::msg::Pose pose_;
  double linear_speed_{0.0};
  double angular_speed_{0.0};
  PlanarVector velocity_{0.0, 0.0};
  double mission_distance_{0.0};
  bool has_odom_{false};
  bool navigation_active_{false};
  std::string robot_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr body_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
};

}  // namespace go2_state_manager

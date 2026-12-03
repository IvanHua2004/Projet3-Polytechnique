// Copyright 2026 INF3995-102
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "go2_state_manager/slope_detector.hpp"

namespace go2_state_manager
{

// Where a robot is along its manual trajectory or patrol, the waypoint counted from 1.
struct TrajectoryProgress
{
  std::size_t waypoint;
  std::size_t waypoint_count;
};

// What the robot's 1 Hz debug line (R.C.1) tells: the robot_state it publishes, and what only the
// robot knows, its battery threshold and whether the ground station still answers.
struct StatusSnapshot
{
  std::string robot_id;
  uint8_t state;
  double battery_percent;
  double low_battery_threshold;
  // In the odom frame; unset until the first odometry arrives.
  std::optional<geometry_msgs::msg::Pose> pose;
  double mission_distance;
  std::optional<double> distance_to_home;
  Slope slope;
  std::optional<TrajectoryProgress> trajectory;
  bool ground_station_lost;
  std::string reason;
};

const char * state_name(uint8_t state);
const char * slope_name(Slope slope);
double yaw_of(const geometry_msgs::msg::Quaternion & orientation);
std::string status_line(const StatusSnapshot & status);

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "geometry_msgs/msg/quaternion.hpp"
#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

double planar_distance(double from_x, double from_y, double to_x, double to_y);

struct Tilt
{
  double roll;
  double pitch;
};

Tilt tilt_of(const geometry_msgs::msg::Quaternion & orientation);

bool tilted_beyond(const geometry_msgs::msg::Quaternion & orientation, double max_tilt_rad);

bool is_unset(const geometry_msgs::msg::Quaternion & orientation);

std::string goal_key(const std::array<uint8_t, GOAL_ID_SIZE> & uuid);

// Two decimals with a decimal comma, for messages the operator reads.
std::string french_decimal(double value);

}  // namespace go2_state_manager

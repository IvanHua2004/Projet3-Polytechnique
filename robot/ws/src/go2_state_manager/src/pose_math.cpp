// Copyright 2026 INF3995-102
#include "go2_state_manager/pose_math.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace go2_state_manager
{

double planar_distance(double from_x, double from_y, double to_x, double to_y)
{
  return std::hypot(to_x - from_x, to_y - from_y);
}

Tilt tilt_of(const geometry_msgs::msg::Quaternion & orientation)
{
  const auto & q = orientation;
  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
  return {std::atan2(sinr_cosp, cosr_cosp), std::asin(sinp)};
}

bool tilted_beyond(const geometry_msgs::msg::Quaternion & orientation, double max_tilt_rad)
{
  const Tilt tilt = tilt_of(orientation);
  return std::abs(tilt.roll) > max_tilt_rad || std::abs(tilt.pitch) > max_tilt_rad;
}

bool is_unset(const geometry_msgs::msg::Quaternion & orientation)
{
  return orientation.w == 0.0 && orientation.x == 0.0 && orientation.y == 0.0 &&
         orientation.z == 0.0;
}

std::string goal_key(const std::array<uint8_t, GOAL_ID_SIZE> & uuid)
{
  return std::string(reinterpret_cast<const char *>(uuid.data()), uuid.size());
}

std::string french_decimal(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f", value);
  std::string decimal = text;
  std::replace(decimal.begin(), decimal.end(), '.', ',');
  return decimal;
}

}  // namespace go2_state_manager

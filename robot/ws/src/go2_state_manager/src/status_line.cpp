// Copyright 2026 INF3995-102
#include "go2_state_manager/status_line.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

#include "go2_msgs/msg/robot_state.hpp"

namespace go2_state_manager
{

namespace
{
constexpr int DECIMALS = 2;
constexpr int BATTERY_DECIMALS = 1;
}  // namespace

const char * state_name(uint8_t state)
{
  using go2_msgs::msg::RobotState;
  switch (state) {
    case RobotState::IDLE: return "IDLE";
    case RobotState::EXPLORING: return "EXPLORING";
    case RobotState::RETURNING: return "RETURNING";
    case RobotState::ERROR: return "ERROR";
    case RobotState::IDENTIFYING: return "IDENTIFYING";
    case RobotState::STARTING: return "STARTING";
    case RobotState::NOT_READY: return "NOT_READY";
    case RobotState::NAVIGATING: return "NAVIGATING";
    default: return "UNKNOWN";
  }
}

const char * slope_name(Slope slope)
{
  switch (slope) {
    case Slope::UP: return "UP";
    case Slope::DOWN: return "DOWN";
    case Slope::FLAT:
    default: return "FLAT";
  }
}

double yaw_of(const geometry_msgs::msg::Quaternion & orientation)
{
  return std::atan2(
    2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
    1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
}

std::string status_line(const StatusSnapshot & status)
{
  std::ostringstream line;
  line << std::fixed << std::setprecision(BATTERY_DECIMALS)
       << "[" << status.robot_id << "] " << state_name(status.state)
       << " | battery " << status.battery_percent << " % (returns at "
       << status.low_battery_threshold << " %)" << std::setprecision(DECIMALS);
  if (status.pose) {
    line << " | odom x=" << status.pose->position.x << " y=" << status.pose->position.y
         << " yaw=" << yaw_of(status.pose->orientation) << " rad";
  } else {
    line << " | no odometry";
  }
  line << " | travelled " << status.mission_distance << " m";
  if (status.distance_to_home) {
    line << " | home " << *status.distance_to_home << " m";
  } else {
    line << " | home unknown";
  }
  line << " | slope " << slope_name(status.slope);
  if (status.trajectory) {
    line << " | waypoint " << status.trajectory->waypoint << "/" <<
      status.trajectory->waypoint_count;
  }
  line << " | ground station " << (status.ground_station_lost ? "LOST" : "OK");
  if (!status.reason.empty()) {
    line << " | reason: " << status.reason;
  }
  return line.str();
}

}  // namespace go2_state_manager

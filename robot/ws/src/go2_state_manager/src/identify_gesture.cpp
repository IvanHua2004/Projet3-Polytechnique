// Copyright 2026 INF3995-102
#include "go2_state_manager/identify_gesture.hpp"

#include <cmath>

namespace go2_state_manager
{

geometry_msgs::msg::Pose identify_pose(const IdentifyGesture & gesture, double elapsed_seconds)
{
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  if (elapsed_seconds <= 0.0 || elapsed_seconds >= gesture.duration) {
    return pose;
  }

  const double envelope = std::sin(M_PI * elapsed_seconds / gesture.duration);
  const double roll =
    gesture.amplitude * envelope * std::sin(2.0 * M_PI * gesture.frequency * elapsed_seconds);

  pose.orientation.x = std::sin(roll / 2.0);
  pose.orientation.w = std::cos(roll / 2.0);
  return pose;
}

}  // namespace go2_state_manager

// Copyright 2026 INF3995-102
#pragma once

#include <geometry_msgs/msg/pose.hpp>

namespace go2_state_manager
{

struct IdentifyGesture
{
  double duration{3.0};
  double amplitude{0.25};
  double frequency{1.0};
};

// Body pose offset for CHAMP's body_pose topic, elapsed_seconds into the gesture:
// a side to side roll that fades in and out, so the body never jerks.
geometry_msgs::msg::Pose identify_pose(const IdentifyGesture & gesture, double elapsed_seconds);

}  // namespace go2_state_manager

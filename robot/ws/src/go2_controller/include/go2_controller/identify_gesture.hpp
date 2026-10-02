#pragma once

#include <geometry_msgs/msg/pose.hpp>

namespace go2_controller
{

struct IdentifyGesture
{
  double duration;
  double amplitude;
  double frequency;
};

// Body pose offset for CHAMP's body_pose topic, elapsed_seconds into the gesture:
// a side to side roll that fades in and out, so the body never jerks.
geometry_msgs::msg::Pose identify_pose(const IdentifyGesture & gesture, double elapsed_seconds);

}

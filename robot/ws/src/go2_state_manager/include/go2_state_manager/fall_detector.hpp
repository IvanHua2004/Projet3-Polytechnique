// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <optional>

#include "geometry_msgs/msg/quaternion.hpp"
#include "go2_state_manager/pose_math.hpp"

namespace go2_state_manager
{

// Tilted past MAX_TILT_RAD for FALL_CONFIRM_SECONDS is a fall, a shorter tilt
// only a stumble.
class FallDetector
{
public:
  // The tilt, once per fall.
  std::optional<Tilt> update(
    const geometry_msgs::msg::Quaternion & orientation, int64_t stamp_nanoseconds);
  bool reported() const;
  // Fallen, or tilted too recently to tell.
  bool tilted() const;

private:
  std::optional<int64_t> tilted_since_;
  bool reported_{false};
};

}  // namespace go2_state_manager

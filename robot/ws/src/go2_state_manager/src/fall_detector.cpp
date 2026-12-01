// Copyright 2026 INF3995-102
#include "go2_state_manager/fall_detector.hpp"

#include <chrono>
#include <cmath>
#include <optional>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

std::optional<Tilt> FallDetector::update(
  const geometry_msgs::msg::Quaternion & orientation, int64_t stamp_nanoseconds)
{
  const Tilt tilt = tilt_of(orientation);
  if (std::abs(tilt.roll) <= MAX_TILT_RAD && std::abs(tilt.pitch) <= MAX_TILT_RAD) {
    tilted_since_.reset();
    return std::nullopt;
  }
  if (!tilted_since_) {
    tilted_since_ = stamp_nanoseconds;
  }
  const std::chrono::nanoseconds tilted{stamp_nanoseconds - *tilted_since_};
  if (std::chrono::duration<double>(tilted).count() < timing::FALL_CONFIRM_SECONDS || reported_) {
    return std::nullopt;
  }
  reported_ = true;
  return tilt;
}

bool FallDetector::reported() const
{
  return reported_;
}

bool FallDetector::tilted() const
{
  return reported_ || tilted_since_.has_value();
}

}  // namespace go2_state_manager

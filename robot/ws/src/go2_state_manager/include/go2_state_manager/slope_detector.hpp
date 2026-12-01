// Copyright 2026 INF3995-102
#pragma once

#include <cstdint>
#include <optional>

#include "geometry_msgs/msg/quaternion.hpp"

namespace go2_state_manager
{

enum class Slope : std::uint8_t
{
  FLAT = 0,
  UP = 1,
  DOWN = 2,
};

struct SlopeThresholds
{
  double enter_rad{0.0};
  double exit_rad{0.0};
  double time_constant_seconds{0.0};
  double moving_speed{0.0};
};

struct PlanarVector
{
  double x;
  double y;
};

PlanarVector up_in_body(const geometry_msgs::msg::Quaternion & orientation);

class SlopeDetector
{
public:
  explicit SlopeDetector(const SlopeThresholds & thresholds);

  Slope update(const PlanarVector & up, const PlanarVector & velocity, double stamp_seconds);
  Slope slope() const {return slope_;}

private:
  SlopeThresholds thresholds_;
  std::optional<double> last_stamp_;
  PlanarVector up_{0.0, 0.0};
  PlanarVector velocity_{0.0, 0.0};
  Slope slope_{Slope::FLAT};
};

}  // namespace go2_state_manager

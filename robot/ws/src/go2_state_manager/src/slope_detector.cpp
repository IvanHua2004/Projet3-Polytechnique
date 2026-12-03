// Copyright 2026 INF3995-102
#include "go2_state_manager/slope_detector.hpp"

#include <algorithm>
#include <cmath>

namespace go2_state_manager
{

namespace
{
void smooth(PlanarVector & value, const PlanarVector & sample, double weight)
{
  value.x += weight * (sample.x - value.x);
  value.y += weight * (sample.y - value.y);
}

double angle_of(double sine)
{
  return std::asin(std::clamp(sine, -1.0, 1.0));
}
}  // namespace

PlanarVector up_in_body(const geometry_msgs::msg::Quaternion & q)
{
  return {2.0 * (q.x * q.z - q.w * q.y), 2.0 * (q.y * q.z + q.w * q.x)};
}

SlopeDetector::SlopeDetector(const SlopeThresholds & thresholds)
: thresholds_(thresholds)
{
}

Slope SlopeDetector::update(
  const PlanarVector & up, const PlanarVector & velocity, double stamp_seconds)
{
  const double elapsed = last_stamp_ ? stamp_seconds - *last_stamp_ : 0.0;
  if (elapsed > 0.0) {
    const double weight = elapsed / (thresholds_.time_constant_seconds + elapsed);
    smooth(up_, up, weight);
    smooth(velocity_, velocity, weight);
  }
  last_stamp_ = stamp_seconds;

  if (angle_of(std::hypot(up_.x, up_.y)) < thresholds_.exit_rad) {
    slope_ = Slope::FLAT;
    return slope_;
  }
  const double speed = std::hypot(velocity_.x, velocity_.y);
  if (speed <= thresholds_.moving_speed) {
    return slope_;
  }
  const double incline = angle_of((velocity_.x * up_.x + velocity_.y * up_.y) / speed);
  if (incline > thresholds_.enter_rad) {
    slope_ = Slope::UP;
  } else if (incline < -thresholds_.enter_rad) {
    slope_ = Slope::DOWN;
  }
  return slope_;
}

}  // namespace go2_state_manager

#include "go2_semantic_mapping/localization.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace go2_semantic_mapping
{

double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

Bearing blob_bearing(double center_x, double width, int image_width, double horizontal_fov)
{
  const double half_image = image_width / 2.0;
  const double focal = half_image / std::tan(horizontal_fov / 2.0);
  return {
    std::atan2(half_image - center_x, focal),
    std::max(MIN_HALF_ANGLE, std::atan2(width / 2.0, focal)),
  };
}

std::vector<Point2D> scan_points(
  const std::vector<float> & ranges, const ScanGeometry & geometry, double max_range)
{
  const double upper = std::min(geometry.range_max, max_range);
  const double lower = std::max(geometry.range_min, MIN_RANGE);
  std::vector<Point2D> points;
  points.reserve(ranges.size());
  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const double range = ranges[index];
    if (!std::isfinite(range) || range < lower || range > upper) {
      continue;
    }
    const double angle = geometry.angle_min + static_cast<double>(index) * geometry.angle_increment;
    points.push_back({range * std::cos(angle), range * std::sin(angle)});
  }
  return points;
}

std::optional<Point2D> locate_from_camera(
  const Bearing & bearing, const std::vector<Point2D> & points, const Pose2D & camera)
{
  std::vector<std::tuple<double, double, double>> candidates;
  for (const auto & point : points) {
    const double dx = point.x - camera.x;
    const double dy = point.y - camera.y;
    const double distance = std::hypot(dx, dy);
    if (distance < MIN_RANGE) {
      continue;
    }
    const double angle = normalize_angle(std::atan2(dy, dx) - camera.yaw);
    if (std::abs(normalize_angle(angle - bearing.center)) <= bearing.half_width) {
      candidates.emplace_back(distance, point.x, point.y);
    }
  }
  if (candidates.empty()) {
    return std::nullopt;
  }
  std::sort(candidates.begin(), candidates.end());
  const auto & chosen = candidates[candidates.size() / RANGE_QUANTILE_DIVISOR];
  return Point2D{std::get<1>(chosen), std::get<2>(chosen)};
}

Point2D transform_point(const Pose2D & pose, const Point2D & point)
{
  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  return {
    pose.x + cos_yaw * point.x - sin_yaw * point.y,
    pose.y + sin_yaw * point.x + cos_yaw * point.y,
  };
}

}  // namespace go2_semantic_mapping

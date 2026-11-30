// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/localization.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace go2_semantic_mapping
{

namespace
{

double range_from(const Pose2D & camera, const Point2D & point)
{
  return std::hypot(point.x - camera.x, point.y - camera.y);
}

double heading_to(const Pose2D & camera, const Point2D & point)
{
  return std::atan2(point.y - camera.y, point.x - camera.x);
}

bool within(double heading, double center, double half_width)
{
  return std::abs(normalize_angle(heading - center)) <= half_width;
}

// Whether the returns just past both sides of the bearing lie behind the face.
// A side with none is open space, which counts as behind.
bool stands_out(
  double face, double heading, double half_width, const std::vector<Point2D> & points,
  const Pose2D & camera)
{
  for (const double side : {-1.0, 1.0}) {
    std::optional<double> furthest;
    for (const auto & point : points) {
      const double offset = side * normalize_angle(heading_to(camera, point) - heading);
      if (offset > half_width && offset <= half_width + FLANK_WIDTH) {
        furthest = std::max(furthest.value_or(0.0), range_from(camera, point));
      }
    }
    if (furthest && *furthest < face + STAND_OUT_DEPTH) {
      return false;
    }
  }
  return true;
}

}  // namespace

double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

double focal_length(int image_width, double horizontal_fov)
{
  return image_width / 2.0 / std::tan(horizontal_fov / 2.0);
}

Bearing blob_bearing(double center_x, double width, int image_width, double horizontal_fov)
{
  const double half_image = image_width / 2.0;
  const double focal = focal_length(image_width, horizontal_fov);
  return {
    std::atan2(half_image - center_x, focal),
    std::atan2(width / 2.0, focal) + BEARING_MARGIN,
  };
}

DistanceWindow distance_window(
  double width_px, double height_px, double focal, const SizeRule & size, double max_range)
{
  if (width_px <= 0.0 || height_px <= 0.0) {
    return {max_range, MIN_RANGE};
  }
  // An object h metres tall at d metres spans focal * h / d pixels.
  return {
    std::max({MIN_RANGE, focal * size.min_height / height_px, focal * size.min_width / width_px}),
    std::min({max_range, focal * size.max_height / height_px, focal * size.max_width / width_px}),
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
  const Bearing & bearing, const DistanceWindow & window, double radius,
  const std::vector<Point2D> & points, const Pose2D & camera)
{
  const double heading = camera.yaw + bearing.center;
  std::optional<double> face;
  for (const auto & point : points) {
    const double range = range_from(camera, point);
    if (range < window.near || range > window.far ||
      !within(heading_to(camera, point), heading, bearing.half_width))
    {
      continue;
    }
    if (!face || range < *face) {
      face = range;
    }
  }
  if (!face || !stands_out(*face, heading, bearing.half_width, points, camera)) {
    return std::nullopt;
  }
  const double reach = *face + radius;
  return Point2D{camera.x + reach * std::cos(heading), camera.y + reach * std::sin(heading)};
}

bool in_clear_view(
  const Point2D & target, double radius, const Pose2D & camera, double horizontal_fov,
  const std::vector<Point2D> & points)
{
  const double range = range_from(camera, target);
  const double heading = heading_to(camera, target);
  if (range < MISS_MIN_RANGE || range > MISS_MAX_RANGE ||
    !within(heading, camera.yaw, horizontal_fov / 2.0 - MISS_FOV_MARGIN))
  {
    return false;
  }
  const double half_width = std::atan2(radius, range) + BEARING_MARGIN;
  const double hidden_below = range - radius - OCCLUSION_TOLERANCE;
  return std::none_of(
    points.begin(), points.end(), [&](const Point2D & point) {
      return range_from(camera, point) < hidden_below &&
             within(heading_to(camera, point), heading, half_width);
    });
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

std::vector<Point2D> transform_points(const Pose2D & pose, const std::vector<Point2D> & points)
{
  std::vector<Point2D> moved;
  moved.reserve(points.size());
  for (const auto & point : points) {
    moved.push_back(transform_point(pose, point));
  }
  return moved;
}

}  // namespace go2_semantic_mapping

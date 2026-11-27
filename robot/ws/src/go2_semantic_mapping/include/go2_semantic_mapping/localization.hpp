#pragma once

#include <optional>
#include <vector>

#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

struct Point2D
{
  double x;
  double y;
};

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

struct ScanGeometry
{
  double angle_min;
  double angle_increment;
  double range_min;
  double range_max;
};

struct Bearing
{
  double center;
  double half_width;
};

double normalize_angle(double angle);

double yaw_from_quaternion(double x, double y, double z, double w);

Bearing blob_bearing(
  double center_x, double width, int image_width,
  double horizontal_fov = DEFAULT_HORIZONTAL_FOV);

std::vector<Point2D> scan_points(
  const std::vector<float> & ranges, const ScanGeometry & geometry,
  double max_range = DEFAULT_MAX_RANGE);

std::optional<Point2D> locate_from_camera(
  const Bearing & bearing, const std::vector<Point2D> & points, const Pose2D & camera);

Point2D transform_point(const Pose2D & pose, const Point2D & point);

}  // namespace go2_semantic_mapping

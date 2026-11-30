// Copyright 2026 INF3995-102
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

// Ranges, in metres from the camera, at which an object could look as big as its blob.
struct DistanceWindow
{
  double near;
  double far;
};

double normalize_angle(double angle);

double yaw_from_quaternion(double x, double y, double z, double w);

double focal_length(int image_width, double horizontal_fov = DEFAULT_HORIZONTAL_FOV);

Bearing blob_bearing(
  double center_x, double width, int image_width,
  double horizontal_fov = DEFAULT_HORIZONTAL_FOV);

DistanceWindow distance_window(
  double width_px, double height_px, double focal, const SizeRule & size,
  double max_range = DEFAULT_MAX_RANGE);

std::vector<Point2D> scan_points(
  const std::vector<float> & ranges, const ScanGeometry & geometry,
  double max_range = DEFAULT_MAX_RANGE);

// The centre of the object seen along bearing: the nearest return inside the
// window is its face, the centre lies radius further along the bearing.
// Nothing when no return in the bearing fits the object's size, or when the
// returns beside it are no further back: the LiDAR then sees a wall behind the
// object or nothing at all, and a guess would be a ghost.
std::optional<Point2D> locate_from_camera(
  const Bearing & bearing, const DistanceWindow & window, double radius,
  const std::vector<Point2D> & points, const Pose2D & camera);

// Whether an object at target should show whole in the camera: near enough,
// away from the image sides, and no return in front of it.
bool in_clear_view(
  const Point2D & target, double radius, const Pose2D & camera, double horizontal_fov,
  const std::vector<Point2D> & points);

Point2D transform_point(const Pose2D & pose, const Point2D & point);

std::vector<Point2D> transform_points(const Pose2D & pose, const std::vector<Point2D> & points);

}  // namespace go2_semantic_mapping

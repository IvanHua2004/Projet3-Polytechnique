// Copyright 2026 INF3995-102
#include "go2_nav/escape_plan.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace go2_nav
{
namespace
{
// Seconds between the poses checked along a candidate.
constexpr double STEP = 0.05;
// Clearance a candidate must gain to be worth driving.
constexpr double GAIN = 0.05;
// Clearance it may lose on the way: less than a cell, to absorb rounding.
constexpr double SLACK = 0.01;

// The least clearance over the views of a point at (ahead, left) in the
// robot's frame, with the robot at poses[i] in views[i].
double point_clearance(
  const std::vector<View> & views, const std::vector<Pose2D> & poses, double ahead, double left,
  double reach)
{
  double least = reach;
  for (size_t i = 0; i < views.size(); ++i) {
    const Pose2D & pose = poses[i];
    const double x = pose.x + ahead * std::cos(pose.yaw) - left * std::sin(pose.yaw);
    const double y = pose.y + ahead * std::sin(pose.yaw) + left * std::cos(pose.yaw);
    least = std::min(least, clearance(views[i].grid, x, y, reach));
  }
  return least;
}

double outline_clearance(
  const std::vector<View> & views, const std::vector<Pose2D> & poses, const Body & body,
  double reach)
{
  const double a = body.length / 2;
  const double b = body.width / 2;
  const std::pair<double, double> outline[] = {
    {a, b}, {a, 0.0}, {a, -b}, {0.0, -b}, {-a, -b}, {-a, 0.0}, {-a, b}, {0.0, b}};
  double least = reach;
  for (const auto & [ahead, left] : outline) {
    least = std::min(least, point_clearance(views, poses, ahead, left, reach));
  }
  return least;
}

std::vector<Pose2D> poses_of(const std::vector<View> & views)
{
  std::vector<Pose2D> poses;
  for (const View & view : views) {
    poses.push_back(view.pose);
  }
  return poses;
}
}  // namespace

double clearance(const Grid & grid, double x, double y, double reach)
{
  const int cells = static_cast<int>(std::ceil(reach / grid.resolution));
  const int cx = static_cast<int>(std::floor((x - grid.origin_x) / grid.resolution));
  const int cy = static_cast<int>(std::floor((y - grid.origin_y) / grid.resolution));
  const int last_x = static_cast<int>(grid.width) - 1;
  const int last_y = static_cast<int>(grid.height) - 1;
  double nearest = reach;
  for (int j = std::max(0, cy - cells); j <= std::min(last_y, cy + cells); ++j) {
    for (int i = std::max(0, cx - cells); i <= std::min(last_x, cx + cells); ++i) {
      if (grid.cost[static_cast<size_t>(j) * grid.width + static_cast<size_t>(i)] != LETHAL) {
        continue;
      }
      const double dx = grid.origin_x + (i + 0.5) * grid.resolution - x;
      const double dy = grid.origin_y + (j + 0.5) * grid.resolution - y;
      nearest = std::min(nearest, std::hypot(dx, dy));
    }
  }
  return nearest;
}

double clearance(const std::vector<View> & views, double reach)
{
  return point_clearance(views, poses_of(views), 0.0, 0.0, reach);
}

double body_clearance(const std::vector<View> & views, const Body & body, double reach)
{
  return outline_clearance(views, poses_of(views), body, reach);
}

double body_limit(const std::vector<View> & views, const Body & body, double floor, double reach)
{
  return std::min(body_clearance(views, body, reach), floor) - SLACK;
}

std::vector<Motion> escape_motions(
  const std::vector<View> & views, const Body & body, const MotionLimits & limits, double floor,
  double reach)
{
  std::vector<Motion> candidates;
  for (const double linear : {limits.speed, -limits.speed}) {
    for (const double angular : {0.0, limits.turn_rate, -limits.turn_rate}) {
      candidates.push_back({linear, 0.0, angular});
    }
  }
  if (limits.lateral_speed > 0.0) {
    candidates.push_back({0.0, limits.lateral_speed, 0.0});
    candidates.push_back({0.0, -limits.lateral_speed, 0.0});
  }

  const std::vector<Pose2D> start = poses_of(views);
  const double from = point_clearance(views, start, 0.0, 0.0, reach);
  const double body_floor = body_limit(views, body, floor, reach);
  std::vector<std::pair<double, Motion>> scored;
  for (const Motion & motion : candidates) {
    const double speed = std::hypot(motion.linear, motion.lateral);
    const int steps = static_cast<int>(std::ceil(limits.distance / speed / STEP));
    std::vector<Pose2D> poses = start;
    bool safe = true;
    for (int step = 0; step < steps && safe; ++step) {
      for (Pose2D & pose : poses) {
        const double c = std::cos(pose.yaw);
        const double s = std::sin(pose.yaw);
        pose.x += (motion.linear * c - motion.lateral * s) * STEP;
        pose.y += (motion.linear * s + motion.lateral * c) * STEP;
        pose.yaw += motion.angular * STEP;
      }
      safe = point_clearance(views, poses, 0.0, 0.0, reach) >= from - SLACK &&
        outline_clearance(views, poses, body, reach) >= body_floor;
    }
    const double end = point_clearance(views, poses, 0.0, 0.0, reach);
    if (safe && end >= from + GAIN) {
      scored.emplace_back(end, motion);
    }
  }
  std::stable_sort(
    scored.begin(), scored.end(), [](const auto & a, const auto & b) {return a.first > b.first;});
  std::vector<Motion> ranked;
  for (const auto & [end, motion] : scored) {
    ranked.push_back(motion);
  }
  return ranked;
}
}  // namespace go2_nav

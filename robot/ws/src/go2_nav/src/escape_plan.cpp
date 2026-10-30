// Copyright 2026 INF3995-102
#include "go2_nav/escape_plan.hpp"

#include <algorithm>
#include <cmath>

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

namespace
{
// The least clearance over the views, with the robot at poses[i] in views[i].
double least_clearance(
  const std::vector<View> & views, const std::vector<Pose2D> & poses, double reach)
{
  double least = reach;
  for (size_t i = 0; i < views.size(); ++i) {
    least = std::min(least, clearance(views[i].grid, poses[i].x, poses[i].y, reach));
  }
  return least;
}
}  // namespace

double clearance(const std::vector<View> & views, double reach)
{
  std::vector<Pose2D> poses;
  for (const View & view : views) {
    poses.push_back(view.pose);
  }
  return least_clearance(views, poses, reach);
}

std::optional<Motion> escape_motion(
  const std::vector<View> & views, double distance, double speed, double turn_rate,
  double reach)
{
  const double from = clearance(views, reach);
  const int steps = static_cast<int>(std::ceil(distance / speed / STEP));
  std::optional<Motion> best;
  double best_end = from + GAIN;
  for (const double linear : {speed, -speed}) {
    for (const double angular : {0.0, turn_rate, -turn_rate}) {
      // The same command moves the robot alike in every view's frame.
      std::vector<Pose2D> poses;
      for (const View & view : views) {
        poses.push_back(view.pose);
      }
      double lowest = from;
      for (int step = 0; step < steps; ++step) {
        for (Pose2D & pose : poses) {
          pose.x += linear * STEP * std::cos(pose.yaw);
          pose.y += linear * STEP * std::sin(pose.yaw);
          pose.yaw += angular * STEP;
        }
        lowest = std::min(lowest, least_clearance(views, poses, reach));
      }
      const double end = least_clearance(views, poses, reach);
      if (lowest >= from - SLACK && end > best_end) {
        best = Motion{linear, angular};
        best_end = end;
      }
    }
  }
  return best;
}
}  // namespace go2_nav

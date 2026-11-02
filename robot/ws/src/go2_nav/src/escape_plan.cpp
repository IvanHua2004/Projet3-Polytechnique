// Copyright 2026 INF3995-102
#include "go2_nav/escape_plan.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint.hpp>

namespace go2_nav
{
namespace
{
using nav2_costmap_2d::Costmap2D;

constexpr double STEP = 0.05;

constexpr double GAIN = 0.05;

constexpr double SLACK = 0.01;

std::vector<Pose2D> poses_of(const std::vector<View> & views)
{
  std::vector<Pose2D> poses;
  for (const View & view : views) {
    poses.push_back(view.pose);
  }
  return poses;
}

double least_clearance(
  const std::vector<View> & views, const std::vector<Pose2D> & poses, double reach)
{
  double least = reach;
  for (size_t i = 0; i < views.size(); ++i) {
    least = std::min(least, clearance(*views[i].costmap, poses[i].x, poses[i].y, reach));
  }
  return least;
}

geometry_msgs::msg::Twist twist(double linear, double lateral, double angular)
{
  geometry_msgs::msg::Twist command;
  command.linear.x = linear;
  command.linear.y = lateral;
  command.angular.z = angular;
  return command;
}

bool outline_clear(
  const std::vector<View> & views, const std::vector<Pose2D> & poses,
  const nav2_costmap_2d::Footprint & outline)
{
  for (size_t i = 0; i < views.size(); ++i) {
    nav2_costmap_2d::FootprintCollisionChecker<std::shared_ptr<Costmap2D>> checker(
      views[i].costmap);
    const double cost = checker.footprintCostAtPose(
      poses[i].x, poses[i].y, poses[i].yaw, outline);
    if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
      return false;
    }
  }
  return true;
}
}  // namespace

bool inscribed(const std::vector<View> & views)
{
  for (const View & view : views) {
    unsigned int mx, my;
    if (!view.costmap->worldToMap(view.pose.x, view.pose.y, mx, my)) {
      continue;
    }
    const unsigned char cost = view.costmap->getCost(mx, my);
    if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
      cost != nav2_costmap_2d::NO_INFORMATION)
    {
      return true;
    }
  }
  return false;
}

double clearance(const Costmap2D & costmap, double x, double y, double reach)
{
  const int cells = static_cast<int>(std::ceil(reach / costmap.getResolution()));
  int cx, cy;
  costmap.worldToMapNoBounds(x, y, cx, cy);
  const int last_x = static_cast<int>(costmap.getSizeInCellsX()) - 1;
  const int last_y = static_cast<int>(costmap.getSizeInCellsY()) - 1;
  double nearest = reach;
  for (int j = std::max(0, cy - cells); j <= std::min(last_y, cy + cells); ++j) {
    for (int i = std::max(0, cx - cells); i <= std::min(last_x, cx + cells); ++i) {
      if (costmap.getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {
        continue;
      }
      double wx, wy;
      costmap.mapToWorld(i, j, wx, wy);
      nearest = std::min(nearest, std::hypot(wx - x, wy - y));
    }
  }
  return nearest;
}

double clearance(const std::vector<View> & views, double reach)
{
  return least_clearance(views, poses_of(views), reach);
}

BodyCheck::BodyCheck(
  const std::vector<View> & views, const nav2_costmap_2d::Footprint & body, double floor)
{
  const std::vector<Pose2D> poses = poses_of(views);
  nav2_costmap_2d::Footprint padded = body;
  nav2_costmap_2d::padFootprint(padded, floor);
  for (const auto & outline : {padded, body}) {
    if (outline_clear(views, poses, outline)) {
      outline_ = outline;
      return;
    }
  }
}

bool BodyCheck::clear(const std::vector<View> & views) const
{
  return clear(views, poses_of(views));
}

bool BodyCheck::clear(const std::vector<View> & views, const std::vector<Pose2D> & poses) const
{
  return !outline_ || outline_clear(views, poses, *outline_);
}

std::vector<geometry_msgs::msg::Twist> escape_motions(
  const std::vector<View> & views, const BodyCheck & body, const MotionLimits & limits,
  double reach)
{
  std::vector<geometry_msgs::msg::Twist> candidates;
  for (const double linear : {limits.speed, -limits.speed}) {
    for (const double angular : {0.0, limits.turn_rate, -limits.turn_rate}) {
      candidates.push_back(twist(linear, 0.0, angular));
    }
  }
  if (limits.lateral_speed > 0.0) {
    candidates.push_back(twist(0.0, limits.lateral_speed, 0.0));
    candidates.push_back(twist(0.0, -limits.lateral_speed, 0.0));
  }

  const std::vector<Pose2D> start = poses_of(views);
  const double from = least_clearance(views, start, reach);
  std::vector<std::pair<double, geometry_msgs::msg::Twist>> scored;
  for (const auto & motion : candidates) {
    const double linear = motion.linear.x;
    const double lateral = motion.linear.y;
    const double speed = std::hypot(linear, lateral);
    const int steps = static_cast<int>(std::ceil(limits.distance / speed / STEP));
    std::vector<Pose2D> poses = start;
    bool safe = true;
    for (int step = 0; step < steps && safe; ++step) {
      for (Pose2D & pose : poses) {
        const double c = std::cos(pose.yaw);
        const double s = std::sin(pose.yaw);
        pose.x += (linear * c - lateral * s) * STEP;
        pose.y += (linear * s + lateral * c) * STEP;
        pose.yaw += motion.angular.z * STEP;
      }
      safe = least_clearance(views, poses, reach) >= from - SLACK && body.clear(views, poses);
    }
    const double end = least_clearance(views, poses, reach);
    if (safe && end >= from + GAIN) {
      scored.emplace_back(end, motion);
    }
  }
  std::stable_sort(
    scored.begin(), scored.end(), [](const auto & a, const auto & b) {return a.first > b.first;});
  std::vector<geometry_msgs::msg::Twist> ranked;
  for (const auto & [end, motion] : scored) {
    ranked.push_back(motion);
  }
  return ranked;
}
}  // namespace go2_nav

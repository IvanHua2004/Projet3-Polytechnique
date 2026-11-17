// Copyright 2026 INF3995-102
#include "go2_nav/cliff_guard.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <optional>
#include <utility>
#include <vector>

namespace go2_nav
{
namespace
{
// angle brought into [-pi, pi).
double wrapped(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  return (angle < 0.0 ? angle + 2.0 * M_PI : angle) - M_PI;
}

bool by_azimuth(const GroundReach & a, const GroundReach & b)
{
  return a.azimuth < b.azimuth;
}

// Ground run of the column nearest azimuth, if one lies within tolerance.
// columns is sorted by wrapped azimuth.
std::optional<double> run_towards(
  const std::vector<GroundReach> & columns, double azimuth, double tolerance)
{
  if (columns.empty()) {
    return std::nullopt;
  }
  const auto after = std::lower_bound(
    columns.begin(), columns.end(), GroundReach{azimuth, 0.0}, by_azimuth);
  // The nearest is on either side of the insertion point, around the circle.
  const GroundReach & next = after == columns.end() ? columns.front() : *after;
  const GroundReach & previous = after == columns.begin() ? columns.back() : *std::prev(after);
  const double to_next = std::abs(wrapped(next.azimuth - azimuth));
  const double to_previous = std::abs(wrapped(previous.azimuth - azimuth));
  const GroundReach & nearest = to_next <= to_previous ? next : previous;
  if (std::min(to_next, to_previous) > tolerance) {
    return std::nullopt;
  }
  return nearest.run;
}
}  // namespace

Point EdgeMemory::centre(const Cell & cell) const
{
  return {
    (static_cast<double>(cell.first) + 0.5) * p_.cell,
    (static_cast<double>(cell.second) + 0.5) * p_.cell};
}

void EdgeMemory::update(
  const std::vector<Point> & edges, const Point & camera,
  const std::vector<GroundReach> & ground, const Point & robot)
{
  std::vector<GroundReach> columns(ground);
  for (GroundReach & column : columns) {
    column.azimuth = wrapped(column.azimuth);
  }
  std::sort(columns.begin(), columns.end(), by_azimuth);

  // Forget edges too far away, and edges the camera now sees ground past.
  for (auto cell = cells_.begin(); cell != cells_.end(); ) {
    const auto [x, y] = centre(*cell);
    bool forget = std::hypot(x - robot.first, y - robot.second) > p_.forget_distance;
    if (!forget) {
      const double dx = x - camera.first;
      const double dy = y - camera.second;
      const std::optional<double> run = run_towards(columns, std::atan2(dy, dx), p_.column_width);
      forget = run && *run >= std::hypot(dx, dy) + p_.clear_margin;
    }
    cell = forget ? cells_.erase(cell) : std::next(cell);
  }

  ++look_;
  for (const Point & edge : edges) {
    const Cell cell{
      static_cast<std::int64_t>(std::floor(edge.first / p_.cell)),
      static_cast<std::int64_t>(std::floor(edge.second / p_.cell))};
    // Continue a streak from the previous look, here or one cell away, since
    // the robot moves between looks.
    int streak = 1;
    for (std::int64_t dx = -1; dx <= 1; ++dx) {
      for (std::int64_t dy = -1; dy <= 1; ++dy) {
        const auto before = pending_.find({cell.first + dx, cell.second + dy});
        if (before != pending_.end() && before->second.look == look_ - 1) {
          streak = std::max(streak, before->second.streak + 1);
        }
      }
    }
    Sighting & sighting = pending_[cell];
    sighting = {look_, sighting.look == look_ ? std::max(sighting.streak, streak) : streak};
    if (sighting.streak >= p_.confirm_looks) {
      cells_.insert(cell);
    }
  }
  for (auto sighting = pending_.begin(); sighting != pending_.end(); ) {
    sighting = sighting->second.look < look_ - 1 ? pending_.erase(sighting) : std::next(sighting);
  }

  points_.clear();
  points_.reserve(cells_.size());
  for (const Cell & cell : cells_) {
    points_.push_back(centre(cell));
  }
}

std::optional<double> edge_ahead(
  const Pose2 & robot, const Velocity & command, const std::vector<Point> & edges,
  const GuardParameters & p)
{
  const double speed = std::hypot(command.x, command.y);
  if (speed < p.min_speed) {
    return std::nullopt;
  }
  // Direction of travel in the edges' frame.
  const double heading = robot.yaw + std::atan2(command.y, command.x);
  const double ahead_x = std::cos(heading);
  const double ahead_y = std::sin(heading);
  std::optional<double> nearest;
  for (const Point & edge : edges) {
    const double dx = edge.first - robot.x;
    const double dy = edge.second - robot.y;
    const double along = dx * ahead_x + dy * ahead_y;
    const double across = std::abs(-dx * ahead_y + dy * ahead_x);
    if (along > 0.0 && along <= p.stop_distance && across <= p.half_width &&
      (!nearest || along < *nearest))
    {
      nearest = along;
    }
  }
  return nearest;
}
}  // namespace go2_nav

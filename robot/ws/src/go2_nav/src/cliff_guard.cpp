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
double wrapped(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}
}  // namespace

void EdgeMemory::update(
  const std::vector<Point> & edges, const Point & camera,
  const std::vector<GroundReach> & ground, const Point & robot)
{
  for (auto cell = cells_.begin(); cell != cells_.end(); ) {
    const double x = (static_cast<double>(cell->first) + 0.5) * p_.cell;
    const double y = (static_cast<double>(cell->second) + 0.5) * p_.cell;
    bool forget = std::hypot(x - robot.first, y - robot.second) > p_.forget_distance;
    if (!forget) {
      // Forgotten too if the column looking its way saw ground well past it.
      const double run = std::hypot(x - camera.first, y - camera.second);
      const double azimuth = std::atan2(y - camera.second, x - camera.first);
      const GroundReach * nearest = nullptr;
      double offset = p_.column_width;
      for (const GroundReach & reach : ground) {
        const double apart = std::abs(wrapped(reach.azimuth - azimuth));
        if (apart <= offset) {
          offset = apart;
          nearest = &reach;
        }
      }
      forget = nearest != nullptr && nearest->run >= run + p_.clear_margin;
    }
    cell = forget ? cells_.erase(cell) : std::next(cell);
  }
  ++look_;
  for (const Point & edge : edges) {
    const std::pair<std::int64_t, std::int64_t> cell{
      static_cast<std::int64_t>(std::floor(edge.first / p_.cell)),
      static_cast<std::int64_t>(std::floor(edge.second / p_.cell))};
    // Seen at the look before, here or a cell away: the robot has moved.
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
}

std::vector<Point> EdgeMemory::edges() const
{
  std::vector<Point> points;
  points.reserve(cells_.size());
  for (const auto & cell : cells_) {
    points.emplace_back(
      (static_cast<double>(cell.first) + 0.5) * p_.cell,
      (static_cast<double>(cell.second) + 0.5) * p_.cell);
  }
  return points;
}

std::optional<double> edge_ahead(
  const Pose2 & robot, const Velocity & command, const std::vector<Point> & edges,
  const GuardParameters & p)
{
  const double speed = std::hypot(command.x, command.y);
  if (speed < p.min_speed) {
    return std::nullopt;
  }
  // The direction of travel, in the edges' frame.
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

Velocity halted(const Velocity & command)
{
  return {0.0, 0.0, command.yaw};
}
}  // namespace go2_nav

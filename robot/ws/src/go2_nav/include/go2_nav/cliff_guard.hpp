// Copyright 2026 INF3995-102
// Remembers the edges cliff_detector finds and stops commands heading for one.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "go2_nav/cliff_detector.hpp"
#include "go2_nav/scan_filter.hpp"

namespace go2_nav
{
struct GuardParameters
{
  // Closest the robot's centre may come to an edge along its motion (m):
  // 0.2 m to the front feet, 0.1 m to stop from 0.3 m/s, and the edge stays in
  // the camera's view.
  double stop_distance{0.9};
  // Half the width swept by the robot (m): half its 0.31 m body plus sway.
  double half_width{0.4};
  // Grid size of the memory (m).
  double cell{0.05};
  // Edges further than this from the robot are forgotten, odometry having
  // drifted by the time it returns (m).
  double forget_distance{3.0};
  // Ground seen this far past a remembered edge clears it (m).
  double clear_margin{0.15};
  // Angular tolerance between an edge and the column that clears it (rad):
  // two columns of the 160 across 85 deg.
  double column_width{0.02};
  // Consecutive looks that must see an edge before it is remembered: a
  // stumble shows a drop for one or two looks, a ledge for many.
  int confirm_looks{3};
  // Commands slower than this are treated as standing still (m/s).
  double min_speed{0.005};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Velocity
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

class EdgeMemory
{
public:
  explicit EdgeMemory(const GuardParameters & parameters)
  : p_(parameters) {}

  // One camera look, all in the odometry frame: the edges found, the camera
  // and robot positions, and the ground reach of each column.
  // O(G log G + C log G + E log P) for G columns, C remembered cells, E new
  // edges and P pending ones.
  void update(
    const std::vector<Point> & edges, const Point & camera,
    const std::vector<GroundReach> & ground, const Point & robot);

  // Centres of the remembered cells, rebuilt by update().
  const std::vector<Point> & edges() const {return points_;}

  bool empty() const {return cells_.empty();}

private:
  using Cell = std::pair<std::int64_t, std::int64_t>;

  // Edges seen but not yet confirmed: the last look that saw each, and how
  // many consecutive looks did.
  struct Sighting
  {
    std::int64_t look;
    int streak;
  };

  Point centre(const Cell & cell) const;

  GuardParameters p_;
  std::set<Cell> cells_;
  std::vector<Point> points_;
  std::map<Cell, Sighting> pending_;
  std::int64_t look_{0};
};

// Distance along the motion from the robot's centre to the nearest edge in its
// path, or nothing. edges and robot share a frame; command is in the robot's.
std::optional<double> edge_ahead(
  const Pose2 & robot, const Velocity & command, const std::vector<Point> & edges,
  const GuardParameters & p);
}  // namespace go2_nav

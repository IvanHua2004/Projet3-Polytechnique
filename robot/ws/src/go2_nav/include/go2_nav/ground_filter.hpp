// Copyright 2026 INF3995-102
// Tell the ground from what stands on it in the Velodyne's cloud, so that the scan made from the
// cloud, and the costmaps and collision monitor reading it, keep walls and obstacles but not
#pragma once

#include <cstddef>
#include <vector>

namespace go2_nav
{
struct Point3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct GroundFilterParameters
{
  // The sensor's position over the ground, in the points' frame: each column
  // fans out from it.
  double sensor_x{0.0};
  double sensor_y{0.0};
  // Points closer than this to the origin are the robot itself, and dropped,
  // as pointcloud_to_laserscan's range_min drops them.
  double self_radius{0.45};
  // Columns the full turn is split into: the Velodyne's 440.
  int columns{440};
  // Steepest rise, as rise over run, from one ground point to the next that is
  // still ground. tan(20 degrees).
  double max_slope{0.364};
  // A shorter run between two points counts as this long, so two points one
  // above the other on a wall read as a steep rise, not as a division by
  // nearly zero. Well above the lidar's 8 mm noise.
  double min_run{0.1};
};

struct GroundSplit
{
  std::vector<Point3> obstacles;
  std::size_t ground{0};
};

GroundSplit split_ground(const std::vector<Point3> & points, const GroundFilterParameters & p);
}  // namespace go2_nav

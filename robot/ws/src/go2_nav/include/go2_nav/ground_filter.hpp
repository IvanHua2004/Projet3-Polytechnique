// Copyright 2026 INF3995-102
// Separates the ground from what stands on it in the Velodyne's cloud, so the
// scan, the costmaps and the collision monitor see walls and obstacles but not
// slopes. A drop is not visible this way: cliff_guard handles it.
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
  // Sensor position in the points' frame: each column fans out from it.
  double sensor_x{0.0};
  double sensor_y{0.0};
  // Points closer than this to the origin are the robot itself (m), as with
  // pointcloud_to_laserscan's range_min.
  double self_radius{0.45};
  // Azimuth columns per turn: the Velodyne's 440.
  int columns{440};
  // Steepest rise (rise / run) from one ground point to the next: tan(20 deg).
  double max_slope{0.364};
  // Minimum run between two points (m), so that two points stacked on a wall
  // read as a steep rise. Well above the lidar's 8 mm noise.
  double min_run{0.1};
};

struct GroundSplit
{
  std::vector<Point3> obstacles;
  std::size_t ground{0};
};

// O(N + sum of k log k) for N points and k points per column.
GroundSplit split_ground(const std::vector<Point3> & points, const GroundFilterParameters & p);
}  // namespace go2_nav

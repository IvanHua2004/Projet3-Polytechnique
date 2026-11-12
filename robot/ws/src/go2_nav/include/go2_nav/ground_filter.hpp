// Copyright 2026 INF3995-102
//
// Tell the ground from what stands on it in the Velodyne's cloud, so that the
// scan made from the cloud, and the costmaps and collision monitor reading it,
// keep walls and obstacles but not slopes.
//
// A height band alone cannot do it. tunnels.sdf's hills rise to 0.45 m and its
// ramp to 1.6 m, above the band's 0.30 m floor, and a trotting body tilts even
// flat ground into the band: both robots there mapped the first hill as a wall
// and stopped in front of it.
//
// So each column of the cloud is walked outward from the sensor instead. A
// point is ground when it continues the ground before it at a slope the Go2
// can walk, however high that ground has climbed; anything steeper stands on
// it. The steepest terrain in tunnels.sdf is 8 degrees and a trotting body
// tilts by up to 7, so 20 degrees keeps both clear of a wall's 90.
//
// A step down is not told from a slope down, and so not reported: the lidar
// cannot. Its lowest beams meet the ground 1.3 to 3.9 m out and far apart, so
// the 7 degree ramp seen from its top falls 0.65 m between two beams 5 m
// apart, as the floor beyond a 1.6 m ledge does seen from 2.5 m. For all this
// filter knows a robot can walk off tunnels.sdf's gallery: what stops it there
// is cliff_guard, from the depth camera (cliff_detector.hpp).
//
// Points are in a gravity-aligned frame whose origin is on the ground under the
// robot: base_footprint.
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

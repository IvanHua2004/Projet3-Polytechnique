// Copyright 2026 INF3995-102
// Drop detection in the depth camera's organized point cloud.
#pragma once

#include <cstddef>
#include <vector>

#include "go2_nav/ground_filter.hpp"

namespace go2_nav
{
struct DepthRay
{
  Point3 direction;  // Unit vector from the camera.
  // Distance to the hit (m): +inf if nothing within range, NaN if no data.
  double range{0.0};
};

struct CliffParameters
{
  // Steepest walkable descent (fall / run): tan(17 deg). tunnels.sdf peaks at
  // 8 deg; the margin covers body tilt.
  double max_slope{0.306};
  // Deepest walkable step (m).
  double max_step{0.15};
  // Same, for the first ground point of a column, measured from the feet. A 13
  // deg roll once put it 0.49 m below them.
  double blind_step{0.6};
  // Steepest rise still counted as ground, as in GroundFilterParameters.
  double max_rise{0.364};
  // Minimum run between two points (m).
  double min_run{0.05};
  // Ground beyond this range is not judged: a ledge and a slope look alike (m).
  double max_edge_range{2.5};
  // Camera far clip (m): a ray without a return short of it hit nothing.
  double sensor_range{9.0};
};

struct CliffEdge
{
  // Last ground point before the drop.
  double x{0.0};
  double y{0.0};
  // Drop depth (m), +inf when the ray hit nothing.
  double depth{0.0};
};

// Unbroken ground seen by one image column, used to clear remembered edges.
struct GroundReach
{
  double azimuth{0.0};  // Column direction from the camera (rad).
  double run{0.0};      // Distance from the camera to the end of the ground (m).
};

struct CliffScan
{
  std::vector<CliffEdge> edges;
  std::vector<GroundReach> ground;  // One per column.
};

// rays: height rows of width pixels, top row first, all starting at camera.
// O(width * height) at worst; each column stops at its first edge or obstacle.
CliffScan find_cliffs(
  const Point3 & camera, const std::vector<DepthRay> & rays, std::size_t width,
  std::size_t height, const CliffParameters & p);
}  // namespace go2_nav

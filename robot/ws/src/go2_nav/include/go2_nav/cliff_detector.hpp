// Copyright 2026 INF3995-102
// Find where the ground ends in a drop too deep to step down, from the depth camera's point
// cloud.
#pragma once

#include <cstddef>
#include <vector>

#include "go2_nav/ground_filter.hpp"

namespace go2_nav
{
// One pixel of the depth image.
struct DepthRay
{
  // Unit vector from the camera.
  Point3 direction;
  // How far along it something was met, in metres. Infinite when nothing was
  // within the camera's range; NaN when the pixel says nothing either way.
  double range{0.0};
};

struct CliffParameters
{
  // Steepest slope still walked down, as fall over run: tan(17 degrees).
  // tunnels.sdf's steepest is 8 degrees, and the transform a cloud is placed
  // with can be a few degrees of body tilt off.
  double max_slope{0.306};
  // Deepest step still walked down, in metres.
  double max_step{0.15};
  // The same for the first ground a column sees, measured from the robot's
  // own footing: see above.
  // 0.35 was not enough: stumbling down a hill, rolled 13 degrees, the robot
  // saw its first ground 0.49 m below its feet.
  double blind_step{0.6};
  // Steepest rise from one ground point to the next that is still ground and
  // not something standing on it, as in GroundFilterParameters.
  double max_rise{0.364};
  // A shorter run between two points counts as this long.
  double min_run{0.05};
  // Ground further than this from the camera is left for later: from there a
  // ledge and a slope look alike anyway.
  double max_edge_range{2.5};
  // The camera's far clip, short of which a ray with nothing on it proves
  // there was nothing to hit.
  double sensor_range{9.0};
};

struct CliffEdge
{
  // Where the ground was last seen before the drop.
  double x{0.0};
  double y{0.0};
  // How far below it the ray landed, in metres; infinite when it never did.
  double depth{0.0};
};

// What one column of the image saw of the ground before anything else: used to
// forget an edge that a later look finds ground over.
struct GroundReach
{
  // Direction of the column from the camera, in radians.
  double azimuth{0.0};
  // Unbroken ground from under the camera out to this far from it, in metres.
  double run{0.0};
};

struct CliffScan
{
  std::vector<CliffEdge> edges;
  std::vector<GroundReach> ground;
};

// rays holds height rows of width pixels, the top row first, as the camera's
// organized cloud does; camera is where they all start.
CliffScan find_cliffs(
  const Point3 & camera, const std::vector<DepthRay> & rays, std::size_t width,
  std::size_t height, const CliffParameters & p);
}  // namespace go2_nav

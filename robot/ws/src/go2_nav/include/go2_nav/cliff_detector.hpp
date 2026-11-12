// Copyright 2026 INF3995-102
//
// Find where the ground ends in a drop too deep to step down, from the depth
// camera's point cloud: the edge of tunnels.sdf's gallery, 1.6 m up, or a
// stair. The Velodyne cannot do it (see ground_filter.hpp); the camera can,
// because its rays are half a degree apart where the lidar's are two.
//
// A ray that passes over an edge lands on whatever lies below, far beyond where
// the ground it should have met was. So each column of the image is walked from
// its lowest ray up, the ground it has seen so far in hand, and each ray is
// asked what the gentlest ground from there to its landing point would be: a
// straight line. Steeper than the Go2 can walk down, and deeper than it can
// step, and the ground is not there: the edge is at the last ground seen.
//
// Asking for the gentlest ground is what tells a ledge from a hill. Over a
// crest a ray also lands far and low, but along a line of a few degrees, which
// a walkable slope explains; seen from 1 m, a ledge's line is the ray's own
// 17 degrees or more, which nothing walkable does. A ledge further off than
// that reads as a slope too, until the robot is close enough for it not to.
//
// A ray that comes back with nothing counts the same way when ground falling
// at the steepest walkable slope would still have been within the camera's
// range: a void deeper than that range returns nothing at all.
//
// Under the camera's lowest ray, 0.7 m ahead of the robot's centre, there is
// no ground in hand to compare with, only the robot's own footing, and that
// is a poor ruler: walking down an 8 degree slope with the cloud placed by a
// transform a few degrees late, the first ray lands 0.2 m below the feet, and
// in simulation the robot was stopped four times down one hill. So a drop
// there has to be deeper, blind_step, to count. Shallower ones are seen before
// they come that close, which is why cliff_guard remembers them.
//
// Rays are in a gravity-aligned frame whose origin is on the ground under the
// robot, base_footprint, as the ground filter's points are.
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
  double blind_step{0.35};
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

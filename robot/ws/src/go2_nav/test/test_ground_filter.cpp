// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "go2_nav/ground_filter.hpp"

using go2_nav::GroundFilterParameters;
using go2_nav::GroundSplit;
using go2_nav::Point3;

namespace
{
// The Velodyne as mounted on the Go2, over base_footprint.
constexpr double SENSOR_X = 0.2;
constexpr double SENSOR_Z = 0.336;
constexpr int COLUMNS = 440;
constexpr int RINGS = 16;
constexpr double HALF_FAN = 0.261799;  // 15 degrees
constexpr double MAX_RANGE = 20.0;
// pointcloud_to_laserscan's band: what used to become the scan.
constexpr double BAND_LOW = 0.30;
constexpr double BAND_HIGH = 0.75;

struct Box
{
  double min_x, max_x, min_y, max_y, min_z, max_z;

  bool contains(double x, double y, double z) const
  {
    return min_x <= x && x <= max_x && min_y <= y && y <= max_y && min_z <= z && z <= max_z;
  }
};

struct Scene
{
  std::function<double(double, double)> ground = [](double, double) {return 0.0;};
  std::vector<Box> boxes;
};

// Every beam marched out until it meets the ground or a box. pitch tilts the
// sensor nose down; the points come back in the frame the filter is told is
// level, as a transform that lags the body would give them.
std::vector<Point3> scan(const Scene & scene, double pitch = 0.0)
{
  std::vector<Point3> points;
  for (int column = 0; column < COLUMNS; ++column) {
    const double azimuth = -M_PI + (column + 0.5) * 2 * M_PI / COLUMNS;
    for (int ring = 0; ring < RINGS; ++ring) {
      const double elevation = -HALF_FAN + ring * 2 * HALF_FAN / (RINGS - 1);
      // The beam in the sensor's frame, then pitched to the world.
      const double bx = std::cos(elevation) * std::cos(azimuth);
      const double by = std::cos(elevation) * std::sin(azimuth);
      const double bz = std::sin(elevation);
      const double wx = bx * std::cos(pitch) + bz * std::sin(pitch);
      const double wz = -bx * std::sin(pitch) + bz * std::cos(pitch);
      for (double t = 0.05; t < MAX_RANGE; t += 0.01) {
        const double x = SENSOR_X + t * wx;
        const double y = t * by;
        const double z = SENSOR_Z + t * wz;
        const bool hit = z <= scene.ground(x, y) ||
          std::any_of(
          scene.boxes.begin(), scene.boxes.end(),
          [&](const Box & box) {return box.contains(x, y, z);});
        if (hit) {
          // Back into the frame the filter believes level.
          points.push_back({SENSOR_X + t * bx, t * by, SENSOR_Z + t * bz});
          break;
        }
      }
    }
  }
  return points;
}

GroundSplit split(const std::vector<Point3> & points)
{
  GroundFilterParameters parameters;
  parameters.sensor_x = SENSOR_X;
  return go2_nav::split_ground(points, parameters);
}

int in_band(const std::vector<Point3> & points)
{
  return static_cast<int>(std::count_if(
           points.begin(), points.end(), [](const Point3 & p) {
             return std::hypot(p.x, p.y) >= 0.45 && BAND_LOW <= p.z && p.z <= BAND_HIGH;
           }));
}

int near(const std::vector<Point3> & points, double x, double y, double within)
{
  return static_cast<int>(std::count_if(
           points.begin(), points.end(), [&](const Point3 & p) {
             return std::hypot(p.x - x, p.y - y) <= within;
           }));
}

// A ridge across the way, rising 0.4 m over 1.6 m on either side: 14 degrees,
// steeper than anything in tunnels.sdf.
double ridge(double x, double)
{
  const double crest = 3.6;
  return std::max(0.0, 0.4 - std::abs(x - crest) * 0.25);
}
}  // namespace

TEST(GroundFilter, flat_floor_is_all_ground)
{
  const GroundSplit result = split(scan(Scene{}));
  EXPECT_TRUE(result.obstacles.empty()) << result.obstacles.size() << " obstacle points";
  EXPECT_GT(result.ground, 0u);
}

// What stopped the robots in tunnels.sdf: the old band kept part of a hill.
TEST(GroundFilter, a_hill_is_ground_though_the_band_would_keep_it)
{
  Scene scene;
  scene.ground = ridge;
  const std::vector<Point3> points = scan(scene);
  ASSERT_GT(in_band(points), 0) << "the scene no longer reproduces the fault";
  EXPECT_EQ(in_band(split(points).obstacles), 0);
}

// A body pitched 7 degrees while the transform still says level.
TEST(GroundFilter, a_tilted_body_does_not_tilt_the_floor_into_a_wall)
{
  for (double pitch : {-0.122, 0.122}) {
    const GroundSplit result = split(scan(Scene{}, pitch));
    EXPECT_EQ(in_band(result.obstacles), 0) << "pitch " << pitch;
  }
}

// A default obstacle from /spawn_obstacle, 0.5 m wide and 1 m tall.
TEST(GroundFilter, an_obstacle_is_kept_in_the_band)
{
  Scene scene;
  scene.boxes.push_back({2.75, 3.25, -0.25, 0.25, 0.0, 1.0});
  const GroundSplit result = split(scan(scene));
  EXPECT_GT(in_band(result.obstacles), 5);
  EXPECT_EQ(near(result.obstacles, 6.0, 0.0, 2.0), 0) << "the floor behind it is ground";
}

// The same obstacle standing on the hill.
TEST(GroundFilter, an_obstacle_on_a_hill_is_kept)
{
  Scene scene;
  scene.ground = ridge;
  scene.boxes.push_back({3.35, 3.85, -0.25, 0.25, 0.0, 1.4});
  const GroundSplit result = split(scan(scene));
  EXPECT_GT(near(result.obstacles, 3.6, 0.0, 0.5), 5);
}

// The 0.25 m box the costmap comments test against, within the 3 m the local
// costmap reads the cloud to.
TEST(GroundFilter, a_low_box_is_kept)
{
  Scene scene;
  scene.boxes.push_back({1.9, 2.15, -0.125, 0.125, 0.0, 0.25});
  const GroundSplit result = split(scan(scene));
  EXPECT_GT(near(result.obstacles, 2.0, 0.0, 0.3), 2);
}

TEST(GroundFilter, a_corridor_keeps_its_walls)
{
  Scene scene;
  scene.boxes.push_back({-20, 20, 1.6, 1.8, 0.0, 4.6});
  scene.boxes.push_back({-20, 20, -1.8, -1.6, 0.0, 4.6});
  const GroundSplit result = split(scan(scene));
  EXPECT_GT(in_band(result.obstacles), 100);
  for (const Point3 & p : result.obstacles) {
    EXPECT_GE(std::abs(p.y), 1.55) << "floor at (" << p.x << ", " << p.y << ")";
  }
}

// From the top of tunnels.sdf's ramp, 7 degrees down to the floor 1.6 m below,
// and from its foot looking up it: both walked, neither a wall.
TEST(GroundFilter, the_ramp_is_ground_both_ways)
{
  const double slope = 1.6 / 12.8;
  Scene down;
  down.ground = [slope](double x, double) {
      return x < 1.0 ? 0.0 : -std::min(1.6, (x - 1.0) * slope);
    };
  EXPECT_TRUE(split(scan(down)).obstacles.empty());
  Scene up;
  up.ground = [slope](double x, double) {
      return x < 1.0 ? 0.0 : std::min(1.6, (x - 1.0) * slope);
    };
  EXPECT_TRUE(split(scan(up)).obstacles.empty());
}

TEST(GroundFilter, the_robot_itself_is_dropped)
{
  std::vector<Point3> points{{0.1, 0.1, 0.3}, {-0.3, 0.2, 0.2}, {2.0, 0.0, 1.0}};
  const GroundSplit result = split(points);
  ASSERT_EQ(result.obstacles.size(), 1u);
  EXPECT_DOUBLE_EQ(result.obstacles[0].x, 2.0);
}

TEST(GroundFilter, points_without_a_return_are_skipped)
{
  std::vector<Point3> points{{INFINITY, 0.0, 0.0}, {NAN, 1.0, 0.0}, {2.0, 0.0, 1.0}};
  EXPECT_EQ(split(points).obstacles.size(), 1u);
}

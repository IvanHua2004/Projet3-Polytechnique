// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

#include "go2_nav/cliff_detector.hpp"

using go2_nav::CliffParameters;
using go2_nav::CliffScan;
using go2_nav::DepthRay;
using go2_nav::Point3;

namespace
{
// The D455 as mounted on the Go2 and as realsense_d455.xacro renders it.
constexpr double CAMERA_AHEAD = 0.28;
constexpr double CAMERA_UP = 0.30;
constexpr double HFOV = 1.489;
constexpr double FAR_CLIP = 10.0;
constexpr std::size_t WIDTH = 160;
constexpr std::size_t HEIGHT = 120;
// Nothing below: a ray over it comes back empty.
const double VOID = -std::numeric_limits<double>::infinity();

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
  // Height of the ground at (x, y), in the world.
  std::function<double(double, double)> ground = [](double, double) {return 0.0;};
  std::vector<Box> boxes;
};

struct Look
{
  Point3 camera;
  std::vector<DepthRay> rays;
  std::size_t width;
};

// What the camera sees with the robot standing at x on the scene's ground,
// its body pitched nose-down by pitch. The rays come back in the robot's
// footprint frame; believed_pitch is what the transform says the pitch is,
// different from the truth when that transform is late.
Look look(
  const Scene & scene, double robot_x = 0.0, double pitch = 0.0, double believed_pitch = NAN,
  std::size_t width = WIDTH)
{
  if (std::isnan(believed_pitch)) {
    believed_pitch = pitch;
  }
  const double robot_z = scene.ground(robot_x, 0.0);
  const auto pitched = [](double angle, double x, double z) {
      return std::pair<double, double>{
      x * std::cos(angle) + z * std::sin(angle), -x * std::sin(angle) + z * std::cos(angle)};
    };
  const auto [mount_x, mount_z] = pitched(pitch, CAMERA_AHEAD, CAMERA_UP);
  const auto [believed_x, believed_z] = pitched(believed_pitch, CAMERA_AHEAD, CAMERA_UP);
  const double focal = static_cast<double>(WIDTH) / 2 / std::tan(HFOV / 2) *
    static_cast<double>(width) / static_cast<double>(WIDTH);
  // Square pixels: with fewer columns the image is the same height, narrower.
  const double row_focal = static_cast<double>(WIDTH) / 2 / std::tan(HFOV / 2);

  Look result;
  result.width = width;
  result.camera = {believed_x, 0.0, believed_z};
  for (std::size_t row = 0; row < HEIGHT; ++row) {
    for (std::size_t column = 0; column < width; ++column) {
      const double left = (static_cast<double>(width) / 2 - (column + 0.5)) / focal;
      const double up = (static_cast<double>(HEIGHT) / 2 - (row + 0.5)) / row_focal;
      const double norm = std::sqrt(1 + left * left + up * up);
      const auto [true_x, true_z] = pitched(pitch, 1 / norm, up / norm);
      const auto [told_x, told_z] = pitched(believed_pitch, 1 / norm, up / norm);
      DepthRay ray;
      ray.direction = {told_x, left / norm, told_z};
      ray.range = std::numeric_limits<double>::infinity();
      for (double t = 0.1; t < FAR_CLIP; t += 0.005) {
        const double x = robot_x + mount_x + t * true_x;
        const double y = t * left / norm;
        const double z = robot_z + mount_z + t * true_z;
        const bool hit = z <= scene.ground(x, y) ||
          std::any_of(
          scene.boxes.begin(), scene.boxes.end(),
          [&](const Box & box) {return box.contains(x, y, z);});
        if (hit) {
          ray.range = t;
          break;
        }
      }
      result.rays.push_back(ray);
    }
  }
  return result;
}

CliffScan find(const Look & seen)
{
  return go2_nav::find_cliffs(seen.camera, seen.rays, seen.width, HEIGHT, CliffParameters{});
}

// A floor that stops at edge, with another one depth below it, or nothing.
Scene ledge(double edge, double depth)
{
  Scene scene;
  scene.ground = [edge, depth](double x, double) {return x < edge ? 0.0 : -depth;};
  return scene;
}

// tunnels.sdf's hills: 3.2 m up at 7.1 degrees from start, then as far down.
Scene hill(double start)
{
  Scene scene;
  scene.ground = [start](double x, double) {
      return std::max(0.0, 0.4 - std::abs(x - start - 3.2) * 0.125);
    };
  return scene;
}
}  // namespace

TEST(CliffDetector, a_flat_floor_has_no_edge_and_is_seen_far_out)
{
  const CliffScan scan = find(look(Scene{}));
  EXPECT_TRUE(scan.edges.empty()) << scan.edges.size() << " edges";
  ASSERT_EQ(scan.ground.size(), WIDTH);
  EXPECT_GT(scan.ground[WIDTH / 2].run, 2.0);
  EXPECT_NEAR(scan.ground[WIDTH / 2].azimuth, 0.0, 0.01);
  EXPECT_GT(scan.ground.front().azimuth, 0.6) << "the first column looks left";
}

// tunnels.sdf's gallery: the edge 1 m ahead of the robot's centre.
TEST(CliffDetector, a_ledge_is_found_at_its_edge)
{
  const double edge = 1.0;
  const CliffScan scan = find(look(ledge(edge, 1.6)));
  ASSERT_GT(scan.edges.size(), 40u);
  int ahead = 0;
  for (const go2_nav::CliffEdge & found : scan.edges) {
    EXPECT_LE(found.x, edge + 0.01) << "past the edge, at y = " << found.y;
    EXPECT_GE(found.x, edge - 0.10) << "short of the edge, at y = " << found.y;
    EXPECT_NEAR(found.depth, 1.6, 0.05);
    ahead += std::abs(found.y) < 0.2;
  }
  EXPECT_GT(ahead, 10);
  // The ground is vouched for up to the edge and no further.
  EXPECT_LE(scan.ground[WIDTH / 2].run, edge - CAMERA_AHEAD + 0.01);
  EXPECT_GT(scan.ground[WIDTH / 2].run, edge - CAMERA_AHEAD - 0.10);
}

// From far off a ledge and a slope down look alike; it is found once the
// robot is close enough for nothing walkable to explain it.
TEST(CliffDetector, a_ledge_reads_as_a_slope_until_the_robot_is_close)
{
  EXPECT_TRUE(find(look(ledge(2.2, 1.6))).edges.empty());
  EXPECT_FALSE(find(look(ledge(1.2, 1.6))).edges.empty());
}

TEST(CliffDetector, a_void_that_returns_nothing_is_found_too)
{
  const double edge = 1.0;
  const CliffScan scan = find(look(ledge(edge, -VOID)));
  ASSERT_GT(scan.edges.size(), 40u);
  for (const go2_nav::CliffEdge & found : scan.edges) {
    EXPECT_LE(found.x, edge + 0.01);
    EXPECT_GE(found.x, edge - 0.10);
    EXPECT_TRUE(std::isinf(found.depth));
  }
}

TEST(CliffDetector, a_step_the_robot_can_take_is_not_an_edge)
{
  EXPECT_TRUE(find(look(ledge(1.0, 0.10))).edges.empty());
}

TEST(CliffDetector, a_step_too_deep_is_an_edge)
{
  EXPECT_FALSE(find(look(ledge(1.0, 0.25))).edges.empty());
}

// Under the camera's lowest ray, with no ground seen before the drop.
TEST(CliffDetector, a_deep_drop_at_the_robots_feet_is_found)
{
  const CliffScan scan = find(look(ledge(0.5, 1.6)));
  ASSERT_GT(scan.edges.size(), 40u);
  for (const go2_nav::CliffEdge & found : scan.edges) {
    EXPECT_LT(std::hypot(found.x, found.y), 1.0);
  }
}

// Every step of the way over a hill: up it, over its crest with the far side
// out of sight, and down it.
TEST(CliffDetector, a_hill_is_never_an_edge)
{
  const Scene scene = hill(1.0);
  for (double x = -1.0; x < 8.0; x += 0.25) {
    const double slope = (scene.ground(x + 0.15, 0.0) - scene.ground(x - 0.15, 0.0)) / 0.3;
    const CliffScan scan = find(look(scene, x, -std::atan(slope), NAN, 16));
    EXPECT_TRUE(scan.edges.empty()) << scan.edges.size() << " edges with the robot at x = " << x;
  }
}

// The same with the cloud placed by a transform 6 degrees off either way, as
// a trotting body makes it: in simulation that stopped the robot four times
// down one hill.
TEST(CliffDetector, a_hill_is_never_an_edge_through_a_late_transform)
{
  const Scene scene = hill(1.0);
  // The first ground of a column judged like the rest: what the fault was.
  CliffParameters as_it_was;
  as_it_was.blind_step = as_it_was.max_step;
  std::size_t as_it_was_edges = 0;
  for (double error : {-0.105, 0.105}) {
    for (double x = -1.0; x < 8.0; x += 0.25) {
      const double slope = (scene.ground(x + 0.15, 0.0) - scene.ground(x - 0.15, 0.0)) / 0.3;
      const double pitch = -std::atan(slope);
      const Look seen = look(scene, x, pitch, pitch + error, 16);
      const CliffScan scan = find(seen);
      EXPECT_TRUE(scan.edges.empty()) <<
        scan.edges.size() << " edges with the robot at x = " << x << ", transform off by " <<
        error;
      as_it_was_edges +=
        go2_nav::find_cliffs(seen.camera, seen.rays, seen.width, HEIGHT, as_it_was).edges.size();
    }
  }
  EXPECT_GT(as_it_was_edges, 0u) << "the scene no longer reproduces the fault";
}

// What that costs: a drop this shallow, already under the lowest ray, is not
// seen from where the robot stands. From further back it is.
TEST(CliffDetector, a_shallow_drop_at_the_robots_feet_needs_an_earlier_look)
{
  EXPECT_TRUE(find(look(ledge(0.5, 0.25))).edges.empty());
  EXPECT_FALSE(find(look(ledge(0.5, 0.25), -0.5)).edges.empty());
}

// tunnels.sdf's ramp from its top, 1.6 m down over 12.8 m.
TEST(CliffDetector, the_top_of_a_ramp_is_not_an_edge)
{
  for (double top : {0.0, 0.4, 0.8, 1.2, 2.0}) {
    Scene scene;
    scene.ground = [top](double x, double) {
        return x < top ? 0.0 : -std::min(1.6, (x - top) * 0.125);
      };
    const CliffScan scan = find(look(scene, 0.0, 0.0, NAN, 16));
    EXPECT_TRUE(scan.edges.empty()) << scan.edges.size() << " edges, ramp from " << top;
  }
}

// A transform a stride late: the floor seems tilted, but it is still whole.
TEST(CliffDetector, a_late_transform_neither_hides_a_ledge_nor_makes_one)
{
  for (double pitch : {-0.087, 0.087}) {
    EXPECT_TRUE(find(look(Scene{}, 0.0, pitch, 0.0, 16)).edges.empty()) << "pitch " << pitch;
    EXPECT_TRUE(find(look(hill(1.0), 0.0, pitch, 0.0, 16)).edges.empty()) << "pitch " << pitch;
    EXPECT_FALSE(find(look(ledge(0.9, 1.6), 0.0, pitch, 0.0, 16)).edges.empty()) <<
      "pitch " << pitch;
  }
}

TEST(CliffDetector, an_obstacle_or_a_wall_is_not_an_edge)
{
  Scene box;
  box.boxes.push_back({1.0, 1.25, -0.125, 0.125, 0.0, 0.25});
  EXPECT_TRUE(find(look(box)).edges.empty());
  Scene wall;
  wall.boxes.push_back({1.5, 1.7, -5.0, 5.0, 0.0, 4.6});
  EXPECT_TRUE(find(look(wall)).edges.empty());
}

// One column is a stray pixel; several side by side are an edge.
TEST(CliffDetector, an_edge_needs_its_neighbours)
{
  Look seen = look(Scene{});
  const auto blank = [&](std::size_t column) {
      for (std::size_t row = HEIGHT - 20; row < HEIGHT - 10; ++row) {
        seen.rays[row * WIDTH + column].range = std::numeric_limits<double>::infinity();
      }
    };
  blank(80);
  EXPECT_TRUE(find(seen).edges.empty());
  blank(79);
  blank(81);
  EXPECT_EQ(find(seen).edges.size(), 3u);
}

TEST(CliffDetector, a_pixel_that_says_nothing_is_skipped)
{
  Look seen = look(Scene{});
  for (std::size_t column = 70; column < 90; ++column) {
    seen.rays[(HEIGHT - 15) * WIDTH + column].range = NAN;
  }
  EXPECT_TRUE(find(seen).edges.empty());
}

TEST(CliffDetector, an_image_of_the_wrong_size_finds_nothing)
{
  const Look seen = look(Scene{}, 0.0, 0.0, NAN, 16);
  EXPECT_TRUE(
    go2_nav::find_cliffs(seen.camera, seen.rays, 17, HEIGHT, CliffParameters{}).edges.empty());
  EXPECT_TRUE(go2_nav::find_cliffs(seen.camera, {}, 0, 0, CliffParameters{}).edges.empty());
}

// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "go2_nav/map_reach.hpp"

namespace
{
using go2_nav::OwnMap;
using go2_nav::ZonePoint;

// From any occupied cell (m), as for a robot of radius 0.35.
constexpr double CLEARANCE = 0.35 + go2_nav::STEP_CLEARANCE_MARGIN;

// A grid and the view step_toward reads it through.
struct Grid
{
  std::vector<int8_t> cells;
  OwnMap map;

  OwnMap view()
  {
    map.cells = cells.data();
    map.size = cells.size();
    return map;
  }
};

// 10 m by 4 m, every cell free, at 0.1 m.
Grid open_map()
{
  Grid grid;
  grid.map.width = 100;
  grid.map.height = 40;
  grid.map.resolution = 0.1;
  grid.cells.assign(static_cast<size_t>(grid.map.width) * grid.map.height, 0);
  return grid;
}

void occupy_column(Grid & grid, int column)
{
  for (int row = 0; row < grid.map.height; ++row) {
    grid.cells[static_cast<size_t>(row) * grid.map.width + column] = 100;
  }
}

// What step_toward finds, the slow way: every free cell sorted by distance to the goal.
std::optional<ZonePoint> brute_force(
  const Grid & grid, const ZonePoint & goal, const go2_nav::Geofence * allowed)
{
  const OwnMap & map = grid.map;
  const int reach = static_cast<int>(std::ceil(CLEARANCE / map.resolution));
  std::vector<std::pair<double, int>> candidates;
  for (int index = 0; index < static_cast<int>(grid.cells.size()); ++index) {
    if (grid.cells[index] >= 0 && grid.cells[index] < 50) {
      const double x = (index % map.width + 0.5) * map.resolution - (goal.x - map.origin_x);
      const double y = (index / map.width + 0.5) * map.resolution - (goal.y - map.origin_y);
      candidates.emplace_back(x * x + y * y, index);
    }
  }
  std::sort(candidates.begin(), candidates.end());
  for (const auto & [distance, index] : candidates) {
    const int column = index % map.width;
    const int row = index / map.width;
    bool clear = true;
    for (int r = std::max(0, row - reach); r <= std::min(map.height - 1, row + reach); ++r) {
      for (int c = std::max(0, column - reach); c <= std::min(map.width - 1, column + reach); ++c) {
        if ((c - column) * (c - column) + (r - row) * (r - row) <= reach * reach &&
          grid.cells[static_cast<size_t>(r) * map.width + c] >= 50)
        {
          clear = false;
        }
      }
    }
    const ZonePoint point{
      map.origin_x + (column + 0.5) * map.resolution, map.origin_y + (row + 0.5) * map.resolution};
    if (clear && (allowed == nullptr || allowed->contains(point))) {
      return point;
    }
  }
  return std::nullopt;
}
}  // namespace

TEST(StepToward, AGoalOnTheMapIsKept)
{
  const auto step = go2_nav::step_toward(open_map().view(), {4.0, 2.0}, CLEARANCE);
  ASSERT_TRUE(step.has_value());
  EXPECT_DOUBLE_EQ(step->x, 4.0);
  EXPECT_DOUBLE_EQ(step->y, 2.0);
}

TEST(StepToward, AGoalOffTheMapBecomesTheClearCellNearestIt)
{
  const auto step = go2_nav::step_toward(open_map().view(), {30.0, 2.0}, CLEARANCE);
  ASSERT_TRUE(step.has_value());
  EXPECT_NEAR(step->x, 9.95, 1e-9);
  EXPECT_NEAR(step->y, 2.05, 0.1);
}

TEST(StepToward, KeepsClearOfWalls)
{
  Grid grid = open_map();
  occupy_column(grid, 99);
  const auto step = go2_nav::step_toward(grid.view(), {30.0, 2.0}, CLEARANCE);
  ASSERT_TRUE(step.has_value());
  EXPECT_LE(step->x, 9.9 - CLEARANCE + 1e-9);
}

TEST(StepToward, WorksInTheSharedFrame)
{
  Grid grid = open_map();
  grid.map.frame_x = 5.0;
  grid.map.frame_y = -1.0;
  grid.map.frame_yaw = M_PI / 2.0;  // the map's x axis is the shared y axis
  const auto step = go2_nav::step_toward(grid.view(), {3.0, 40.0}, CLEARANCE);
  ASSERT_TRUE(step.has_value());
  EXPECT_NEAR(step->y, -1.0 + 9.95, 1e-9);
  EXPECT_NEAR(step->x, 3.0, 0.1);
}

TEST(StepToward, StaysInsideTheZoneAllowed)
{
  const auto zone = go2_nav::Geofence::from({{0.0, 0.0}, {6.0, 0.0}, {6.0, 4.0}, {0.0, 4.0}});
  ASSERT_TRUE(zone.has_value());
  const auto step = go2_nav::step_toward(open_map().view(), {30.0, 2.0}, CLEARANCE, &*zone);
  ASSERT_TRUE(step.has_value());
  EXPECT_LE(step->x, 6.0);
  EXPECT_GT(step->x, 5.8);
}

TEST(StepToward, NothingWhenTheMapHasNoClearCell)
{
  Grid grid = open_map();
  for (int column = 0; column < grid.map.width; column += 3) {
    occupy_column(grid, column);
  }
  EXPECT_FALSE(go2_nav::step_toward(grid.view(), {30.0, 2.0}, CLEARANCE).has_value());
}

// The ring search finds what sorting every free cell would, on maps of walls and unknown cells.
TEST(StepToward, FindsWhatSortingEveryCellWould)
{
  std::mt19937 random(7);
  std::uniform_int_distribution<int> kind(0, 99);
  std::uniform_real_distribution<double> around(-15.0, 25.0);
  const auto zone = go2_nav::Geofence::from({{2.0, 0.5}, {9.0, 0.5}, {9.0, 3.5}, {2.0, 3.5}});
  ASSERT_TRUE(zone.has_value());
  for (int trial = 0; trial < 40; ++trial) {
    Grid grid = open_map();
    grid.map.origin_x = -1.0;
    for (int8_t & cell : grid.cells) {
      const int k = kind(random);
      cell = k == 0 ? 100 : (k < 20 ? -1 : 0);  // 1 % walls, 19 % unknown
    }
    const ZonePoint goal{around(random), around(random)};
    const go2_nav::Geofence * allowed = trial % 2 == 0 ? nullptr : &*zone;
    const auto expected = brute_force(grid, goal, allowed);
    const auto found = go2_nav::step_toward(grid.view(), goal, CLEARANCE, allowed);
    const bool on_map = goal.x >= -1.0 + go2_nav::MAP_EDGE_MARGIN &&
      goal.y >= go2_nav::MAP_EDGE_MARGIN &&
      goal.x <= 9.0 - go2_nav::MAP_EDGE_MARGIN && goal.y <= 4.0 - go2_nav::MAP_EDGE_MARGIN;
    if (on_map) {
      continue;
    }
    ASSERT_EQ(found.has_value(), expected.has_value()) << "trial " << trial;
    if (found) {
      EXPECT_DOUBLE_EQ(found->x, expected->x) << "trial " << trial;
      EXPECT_DOUBLE_EQ(found->y, expected->y) << "trial " << trial;
    }
  }
}

// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "go2_nav/map_reach.hpp"

namespace
{
using go2_nav::OwnMap;
using go2_nav::ZonePoint;

// 10 m by 4 m, every cell free, at 0.1 m.
OwnMap open_map()
{
  OwnMap map;
  map.width = 100;
  map.height = 40;
  map.resolution = 0.1;
  map.cells.assign(static_cast<size_t>(map.width) * map.height, 0);
  return map;
}

void occupy_column(OwnMap & map, int column)
{
  for (int row = 0; row < map.height; ++row) {
    map.cells[static_cast<size_t>(row) * map.width + column] = 100;
  }
}
}  // namespace

TEST(StepToward, AGoalOnTheMapIsKept)
{
  const auto step = go2_nav::step_toward(open_map(), {4.0, 2.0});
  ASSERT_TRUE(step.has_value());
  EXPECT_DOUBLE_EQ(step->x, 4.0);
  EXPECT_DOUBLE_EQ(step->y, 2.0);
}

TEST(StepToward, AGoalOffTheMapBecomesTheClearCellNearestIt)
{
  const auto step = go2_nav::step_toward(open_map(), {30.0, 2.0});
  ASSERT_TRUE(step.has_value());
  EXPECT_NEAR(step->x, 9.95, 1e-9);
  EXPECT_NEAR(step->y, 2.05, 0.1);
}

TEST(StepToward, KeepsClearOfWalls)
{
  OwnMap map = open_map();
  occupy_column(map, 99);
  const auto step = go2_nav::step_toward(map, {30.0, 2.0});
  ASSERT_TRUE(step.has_value());
  EXPECT_LE(step->x, 9.9 - go2_nav::STEP_CLEARANCE + 1e-9);
}

TEST(StepToward, WorksInTheSharedFrame)
{
  OwnMap map = open_map();
  map.frame_x = 5.0;
  map.frame_y = -1.0;
  map.frame_yaw = M_PI / 2.0;  // the map's x axis is the shared y axis
  const auto step = go2_nav::step_toward(map, {3.0, 40.0});
  ASSERT_TRUE(step.has_value());
  EXPECT_NEAR(step->y, -1.0 + 9.95, 1e-9);
  EXPECT_NEAR(step->x, 3.0, 0.1);
}

TEST(StepToward, StaysInsideTheZoneAllowed)
{
  const auto zone = go2_nav::Geofence::from({{0.0, 0.0}, {6.0, 0.0}, {6.0, 4.0}, {0.0, 4.0}});
  ASSERT_TRUE(zone.has_value());
  const auto step = go2_nav::step_toward(open_map(), {30.0, 2.0}, &*zone);
  ASSERT_TRUE(step.has_value());
  EXPECT_LE(step->x, 6.0);
  EXPECT_GT(step->x, 5.8);
}

TEST(StepToward, NothingWhenTheMapHasNoClearCell)
{
  OwnMap map = open_map();
  for (int column = 0; column < map.width; column += 3) {
    occupy_column(map, column);
  }
  EXPECT_FALSE(go2_nav::step_toward(map, {30.0, 2.0}).has_value());
}

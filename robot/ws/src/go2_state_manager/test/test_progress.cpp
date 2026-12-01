// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <limits>

#include "go2_state_manager/progress.hpp"

using go2_state_manager::PROGRESS_DISTANCE;
using go2_state_manager::Progress;

TEST(Progress, OnlyAGainOfProgressDistanceOnTheBestStartsTheMissesAgain)
{
  Progress progress;
  EXPECT_TRUE(progress.record(10.0));
  progress.misses = 2;

  EXPECT_FALSE(progress.record(10.0 - PROGRESS_DISTANCE / 2.0));
  EXPECT_EQ(progress.misses, 2);
  EXPECT_DOUBLE_EQ(progress.best, 10.0);

  EXPECT_TRUE(progress.record(10.0 - 2.0 * PROGRESS_DISTANCE));
  EXPECT_EQ(progress.misses, 0);
  EXPECT_DOUBLE_EQ(progress.best, 10.0 - 2.0 * PROGRESS_DISTANCE);
}

TEST(Progress, NoPositionIsNoProgress)
{
  Progress progress;
  EXPECT_FALSE(progress.record(std::numeric_limits<double>::infinity()));
}

// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "go2_sim_tools/clock_throttle.hpp"

using go2_sim_tools::ClockThrottle;

namespace
{
constexpr int64_t MS = 1000000;

// The ticks, in ms, that pass when Gazebo ticks every 1 ms from first to last.
std::vector<int64_t> passed(ClockThrottle & throttle, int64_t first, int64_t last)
{
  std::vector<int64_t> out;
  for (int64_t ms = first; ms <= last; ++ms) {
    if (throttle.pass(ms * MS)) {
      out.push_back(ms);
    }
  }
  return out;
}
}  // namespace

TEST(ClockThrottle, passes_the_first_tick_then_one_per_period_on_its_multiples)
{
  ClockThrottle throttle(4 * MS);
  EXPECT_EQ(passed(throttle, 1, 13), (std::vector<int64_t>{1, 4, 8, 12}));
}

TEST(ClockThrottle, holds_a_repeated_tick)
{
  ClockThrottle throttle(4 * MS);
  EXPECT_TRUE(throttle.pass(8 * MS));
  EXPECT_FALSE(throttle.pass(8 * MS));
}

TEST(ClockThrottle, passes_a_jump_forward_at_once)
{
  ClockThrottle throttle(4 * MS);
  EXPECT_TRUE(throttle.pass(4 * MS));
  EXPECT_TRUE(throttle.pass(500 * MS + 1));
  EXPECT_FALSE(throttle.pass(501 * MS));
}

TEST(ClockThrottle, passes_a_reset_and_counts_from_it)
{
  ClockThrottle throttle(4 * MS);
  passed(throttle, 0, 100);
  EXPECT_EQ(passed(throttle, 0, 9), (std::vector<int64_t>{0, 4, 8}));
}

// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "go2_nav/scan_filter.hpp"

namespace
{
// Four beams: ahead, left, behind, right.
constexpr double QUARTER = M_PI / 2;
constexpr float INF = std::numeric_limits<float>::infinity();

using Ranges = std::vector<float>;
}  // namespace

TEST(MaskRanges, a_beam_ending_on_another_robot_reads_as_no_return)
{
  const Ranges masked = go2_nav::mask_ranges({2.5, 2.0, 1.0, 3.0}, 0.0, QUARTER, {{2.6, 0.0}}, 0.7);
  EXPECT_EQ(masked, (Ranges{INF, 2.0, 1.0, 3.0}));
}

TEST(MaskRanges, a_wall_behind_the_other_robot_is_kept)
{
  EXPECT_EQ(go2_nav::mask_ranges({5.0}, 0.0, QUARTER, {{2.5, 0.0}}, 0.7), Ranges{5.0});
}

TEST(MaskRanges, without_other_robots_the_scan_is_unchanged)
{
  EXPECT_EQ(go2_nav::mask_ranges({1.0, INF}, 0.0, QUARTER, {}, 0.7), (Ranges{1.0, INF}));
}

TEST(PaintRanges, a_beam_crossing_another_robot_stops_at_its_safety_disc)
{
  // Ahead: a wall at 5 m behind a robot at 2 m, disc radius 0.5.
  const Ranges painted = go2_nav::paint_ranges({5.0, 2.0}, 0.0, QUARTER, {{2.0, 0.0}}, 0.5, 0.45);
  EXPECT_EQ(painted, (Ranges{1.5, 2.0}));
}

TEST(PaintRanges, a_beam_with_no_return_still_sees_the_other_robot)
{
  EXPECT_EQ(go2_nav::paint_ranges({INF}, 0.0, QUARTER, {{2.0, 0.0}}, 0.5, 0.45), Ranges{1.5});
}

TEST(PaintRanges, inside_the_disc_the_obstacle_is_as_close_as_the_scan_allows)
{
  EXPECT_EQ(go2_nav::paint_ranges({5.0}, 0.0, QUARTER, {{0.2, 0.0}}, 0.5, 0.45), Ranges{0.45f});
}

TEST(PaintRanges, a_robot_behind_the_beam_is_ignored)
{
  EXPECT_EQ(go2_nav::paint_ranges({5.0}, 0.0, QUARTER, {{-2.0, 0.0}}, 0.5, 0.45), Ranges{5.0});
}

TEST(PaintRanges, a_nan_range_stays_nan)
{
  const Ranges painted = go2_nav::paint_ranges(
    {std::numeric_limits<float>::quiet_NaN()}, 0.0, QUARTER, {{2.0, 0.0}}, 0.5, 0.45);
  EXPECT_TRUE(std::isnan(painted[0]));
}

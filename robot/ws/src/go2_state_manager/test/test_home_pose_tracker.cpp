// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <optional>

#include "geometry_msgs/msg/pose.hpp"
#include "go2_state_manager/home_pose_tracker.hpp"

using go2_state_manager::HomePoseTracker;

namespace
{

geometry_msgs::msg::Pose make_pose(double x, double y, double z = 0.0)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

}  // namespace

TEST(HomePoseTracker, MissingPoseProducesEmptyDistanceAndNeitherArrivedNorAway)
{
  HomePoseTracker tracker;
  tracker.configure(1.0, "map", false, 0.0, 0.0);
  tracker.record_home(make_pose(2.0, 3.0));

  const std::optional<geometry_msgs::msg::Pose> missing = std::nullopt;
  const auto dist = tracker.distance_to_home(missing);
  EXPECT_FALSE(dist.has_value());
  EXPECT_FALSE(tracker.is_within_tolerance(dist));
  EXPECT_FALSE(tracker.is_away(dist));
}

TEST(HomePoseTracker, RecordsInitialOdomAndPreservesGlobalFrameOverOdomFrame)
{
  HomePoseTracker tracker;
  tracker.configure(1.0, "map", false, 0.0, 0.0);
  tracker.record_initial_odom(make_pose(1.5, -2.5, 0.3), "go2/odom");

  EXPECT_TRUE(tracker.has_home_pose());
  EXPECT_EQ(tracker.frame_id(), "map");
  EXPECT_DOUBLE_EQ(tracker.home_pose().position.x, 1.5);
  EXPECT_DOUBLE_EQ(tracker.home_pose().position.y, -2.5);
}

TEST(HomePoseTracker, ConfiguredHomeAppliesPlanarTranslationOffsetToOdomFallback)
{
  HomePoseTracker tracker;
  tracker.configure(1.0, "map", true, 5.0, -3.0);
  tracker.record_initial_odom(make_pose(1.0, 2.0), "odom");

  EXPECT_DOUBLE_EQ(tracker.home_pose().position.x, 5.0);
  EXPECT_DOUBLE_EQ(tracker.home_pose().position.y, -3.0);

  const auto current = tracker.odom_pose_in_home_frame(make_pose(4.0, 6.0));
  EXPECT_DOUBLE_EQ(current.position.x, 8.0);
  EXPECT_DOUBLE_EQ(current.position.y, 1.0);
  EXPECT_DOUBLE_EQ(tracker.distance_to_home(current), 5.0);

  const std::optional<double> dist = tracker.distance_to_home(std::make_optional(current));
  ASSERT_TRUE(dist.has_value());
  EXPECT_FALSE(tracker.is_within_tolerance(dist));
  EXPECT_TRUE(tracker.is_away(dist));
}

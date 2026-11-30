// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "go2_state_manager/geofence_policy.hpp"

using go2_state_manager::GeofencePolicy;

namespace
{

geometry_msgs::msg::Point make_point(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

std::vector<geometry_msgs::msg::Point> make_box(
  double min_x, double min_y, double max_x, double max_y)
{
  return {
    make_point(min_x, min_y),
    make_point(max_x, min_y),
    make_point(max_x, max_y),
    make_point(min_x, max_y)};
}

}  // namespace

TEST(GeofencePolicy, RejectsInvalidOperatingAreaConfiguration)
{
  GeofencePolicy policy;
  EXPECT_THROW(policy.configure(0.35, {0.0, 1.0}), std::invalid_argument);
  EXPECT_NO_THROW(policy.configure(0.35, {-5.0, -5.0, 5.0, 5.0}));
}

TEST(GeofencePolicy, ValidatesZonesTracksReentryAndClearsCleanly)
{
  GeofencePolicy policy;
  policy.configure(0.35, {-10.0, -10.0, 10.0, 10.0});

  std::optional<go2_nav::Geofence> parsed;
  EXPECT_TRUE(policy.refusal(make_box(-1.0, -1.0, 3.0, 1.0), parsed).empty());
  ASSERT_TRUE(parsed.has_value());

  policy.set_zone(*parsed);
  EXPECT_TRUE(policy.zone().has_value());
  EXPECT_TRUE(policy.reentry_pending());
  EXPECT_TRUE(policy.same_as_current(parsed));
  EXPECT_TRUE(policy.can_reenter(true, false, true));
  EXPECT_FALSE(policy.can_reenter(true, true, true));

  const auto outside = policy.first_waypoint_outside({make_point(0.5, 0.0), make_point(5.0, 0.0)});
  ASSERT_TRUE(outside.has_value());
  EXPECT_EQ(*outside, 1U);

  EXPECT_TRUE(policy.clear());
  EXPECT_FALSE(policy.zone().has_value());
  EXPECT_FALSE(policy.reentry_pending());
  EXPECT_FALSE(policy.clear());
}

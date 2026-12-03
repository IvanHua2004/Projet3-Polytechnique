// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "go2_nav/geofence.hpp"

namespace
{
using go2_nav::Geofence;
using go2_nav::ZonePoint;

constexpr double EPSILON = 1e-9;

// The 3 m by 2 m rectangle the dashboard sends for min (0, 0), max (3, 2).
Geofence rectangle(double min_x, double min_y, double max_x, double max_y)
{
  const std::vector<ZonePoint> corners{{min_x, min_y}, {max_x, min_y}, {max_x, max_y},
    {min_x, max_y}};
  const auto zone = Geofence::from(corners);
  EXPECT_TRUE(zone.has_value());
  return *zone;
}

TEST(GeofenceTest, RefusesWhatIsNotAConvexPolygon)
{
  std::string why;
  EXPECT_FALSE(Geofence::from({{0, 0}, {1, 0}}, &why));
  EXPECT_EQ(why, "La zone doit avoir au moins 3 sommets");
  EXPECT_FALSE(Geofence::from({{0, 0}, {1, 0}, {NAN, 1}}, &why));
  EXPECT_EQ(why, "Les sommets de la zone doivent avoir des coordonnées finies");
  EXPECT_FALSE(Geofence::from({{0, 0}, {1, 0}, {2, 0}}, &why));
  EXPECT_EQ(why, "La zone n'a pas de surface");
  EXPECT_FALSE(Geofence::from({{0, 0}, {0, 0}, {0, 0}, {1, 1}}, &why));
  EXPECT_EQ(why, "La zone n'a pas de surface");
  // An L shape, and a star whose every turn goes the same way.
  EXPECT_FALSE(Geofence::from({{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}}, &why));
  EXPECT_EQ(why, "La zone doit être convexe");
  std::vector<ZonePoint> star;
  for (int k = 0; k < 5; ++k) {
    const double angle = 2.0 * M_PI * ((2 * k) % 5) / 5.0;
    star.push_back({std::cos(angle), std::sin(angle)});
  }
  EXPECT_FALSE(Geofence::from(star, &why));
  EXPECT_EQ(why, "La zone doit être convexe");
}

TEST(GeofenceTest, RefusesASpikeButNotAStraightVertexRoundedToFloats)
{
  std::string why;
  EXPECT_FALSE(Geofence::from({{0, 0}, {4, 0}, {3, 1}, {4, 0}, {4, 4}, {0, 4}}, &why));
  EXPECT_EQ(why, "La zone doit être convexe");
  const auto rounded = [](double value) {return static_cast<double>(static_cast<float>(value));};
  EXPECT_TRUE(
    Geofence::from(
      {{0, 0}, {rounded(10.0 / 3.0), rounded(1.0 / 3.0)}, {10, 1}, {10, 11}, {0, 10}}));
}

TEST(GeofenceTest, TakesEitherOrderAndRepeatedVertices)
{
  const auto clockwise = Geofence::from({{0, 2}, {3, 2}, {3, 0}, {0, 0}, {0, 2}});
  ASSERT_TRUE(clockwise.has_value());
  EXPECT_EQ(clockwise->vertices().size(), 4U);
  EXPECT_NEAR(clockwise->area(), 6.0, EPSILON);
  EXPECT_TRUE(clockwise->contains({1.5, 1.0}));
}

TEST(GeofenceTest, DepthIsTheDistanceToTheNearestEdge)
{
  const Geofence zone = rectangle(0, 0, 3, 2);
  EXPECT_NEAR(zone.depth({1.5, 1.0}), 1.0, EPSILON);
  EXPECT_NEAR(zone.depth({0.2, 1.0}), 0.2, EPSILON);
  EXPECT_LT(zone.depth({-0.5, 1.0}), 0.0);
  EXPECT_TRUE(zone.contains({0.2, 1.0}, 0.2));
  EXPECT_FALSE(zone.contains({0.2, 1.0}, 0.35));
  EXPECT_TRUE(zone.contains({0.0, 0.0}));
  EXPECT_FALSE(zone.contains({3.01, 1.0}));
}

TEST(GeofenceTest, ShrinksByMovingEveryEdgeIn)
{
  const Geofence zone = rectangle(0, 0, 3, 2);
  const auto inner = zone.shrunk(0.5);
  ASSERT_TRUE(inner.has_value());
  EXPECT_NEAR(inner->area(), 2.0 * 1.0, EPSILON);
  EXPECT_TRUE(inner->contains({0.5, 0.5}));
  EXPECT_FALSE(inner->contains({0.4, 1.0}));
  EXPECT_TRUE(zone.fits(0.99));
  EXPECT_FALSE(zone.fits(1.0));

  // A triangle loses its short edges' worth too: still exact.
  const auto triangle = Geofence::from({{0, 0}, {4, 0}, {0, 3}});
  ASSERT_TRUE(triangle.has_value());
  const auto smaller = triangle->shrunk(0.5);
  ASSERT_TRUE(smaller.has_value());
  for (const ZonePoint & vertex : smaller->vertices()) {
    EXPECT_NEAR(triangle->depth(vertex), 0.5, 1e-6);
  }
}

TEST(GeofenceTest, EntryPointIsTheNearestPointDeepEnough)
{
  const Geofence zone = rectangle(0, 0, 3, 2);
  // Beside the zone: straight in, to margin from the edge.
  const auto beside = zone.entry_point({-2.0, 1.0}, 0.7);
  ASSERT_TRUE(beside.has_value());
  EXPECT_NEAR(beside->x, 0.7, EPSILON);
  EXPECT_NEAR(beside->y, 1.0, EPSILON);
  // Off a corner: the shrunk zone's corner.
  const auto corner = zone.entry_point({5.0, 4.0}, 0.7);
  ASSERT_TRUE(corner.has_value());
  EXPECT_NEAR(corner->x, 2.3, EPSILON);
  EXPECT_NEAR(corner->y, 1.3, EPSILON);
  // Already deep enough: stays.
  const auto inside = zone.entry_point({1.5, 1.0}, 0.7);
  ASSERT_TRUE(inside.has_value());
  EXPECT_NEAR(inside->x, 1.5, EPSILON);
  EXPECT_NEAR(inside->y, 1.0, EPSILON);
  // Nothing is that deep.
  EXPECT_FALSE(zone.entry_point({-2.0, 1.0}, 1.2).has_value());
}

TEST(GeofenceTest, WithinNeedsEveryVertexInside)
{
  const Geofence lab = rectangle(-5, -5, 5, 5);
  EXPECT_TRUE(rectangle(0, 0, 3, 2).within(lab));
  EXPECT_TRUE(lab.within(lab));
  EXPECT_FALSE(rectangle(4, 0, 6, 2).within(lab));
}

TEST(GeofenceTest, RowSpanFollowsTheEdges)
{
  const Geofence zone = rectangle(0, 0, 3, 2);
  const auto row = zone.row_span(1.0);
  ASSERT_TRUE(row.has_value());
  EXPECT_NEAR(row->first, 0.0, EPSILON);
  EXPECT_NEAR(row->second, 3.0, EPSILON);
  EXPECT_FALSE(zone.row_span(2.5).has_value());
  EXPECT_FALSE(zone.row_span(-0.1).has_value());

  // A square turned 45 degrees: the span narrows towards its corners.
  const auto diamond = Geofence::from({{0, -1}, {1, 0}, {0, 1}, {-1, 0}});
  ASSERT_TRUE(diamond.has_value());
  const auto near_top = diamond->row_span(0.75);
  ASSERT_TRUE(near_top.has_value());
  EXPECT_NEAR(near_top->first, -0.25, EPSILON);
  EXPECT_NEAR(near_top->second, 0.25, EPSILON);
}
}  // namespace

TEST(GeofenceTest, EntryPointKeepsClearOfThePointsTaken)
{
  const Geofence zone = rectangle(0, 0, 3, 2);
  const ZonePoint robot{-2.0, 1.0};
  // Nothing taken: the nearest point.
  const auto alone = zone.entry_point(robot, 0.7, {}, 1.2);
  ASSERT_TRUE(alone.has_value());
  EXPECT_NEAR(alone->x, 0.7, EPSILON);
  // Its nearest point taken by another robot: the nearest one 1.2 m away from it.
  const auto other = zone.entry_point(robot, 0.7, {{0.7, 1.0}}, 1.2);
  ASSERT_TRUE(other.has_value());
  EXPECT_GE(std::hypot(other->x - 0.7, other->y - 1.0), 1.2 - 1e-9);
  EXPECT_TRUE(zone.contains(*other, 0.7 - 1e-6));
  // No room anywhere: the nearest point all the same.
  const auto crowded = zone.entry_point(robot, 0.7, {{1.5, 1.0}}, 5.0);
  ASSERT_TRUE(crowded.has_value());
  EXPECT_NEAR(crowded->x, 0.7, EPSILON);
}

// Each robot reads the other's position a moment late: both must still agree on who goes first.
TEST(SharedEntryPoint, TwoRobotsAtNearlyTheSameDistanceAgreeFromEitherView)
{
  const auto zone = go2_nav::Geofence::from({{-1.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {-1.0, 1.0}});
  ASSERT_TRUE(zone.has_value());
  const ZonePoint first{5.0, 0.3};
  const ZonePoint second{5.0, -0.3};
  const ZonePoint first_seen{5.0001, 0.3};
  const ZonePoint second_seen{4.9999, -0.3};
  const double clearance = 1.2;
  const auto from_first = go2_nav::shared_entry_point(
    *zone, {{"go2_1", first}, {"go2_2", second_seen}}, "go2_1", 0.35, 0.7, clearance);
  const auto from_second = go2_nav::shared_entry_point(
    *zone, {{"go2_1", first_seen}, {"go2_2", second}}, "go2_2", 0.35, 0.7, clearance);
  ASSERT_TRUE(from_first.has_value());
  ASSERT_TRUE(from_second.has_value());
  EXPECT_GE(
    std::hypot(from_first->x - from_second->x, from_first->y - from_second->y), clearance - 1e-3);
}

TEST(SharedEntryPoint, ARobotAlreadyInsideIsKeptClearOf)
{
  const auto zone = go2_nav::Geofence::from({{-1.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {-1.0, 1.0}});
  ASSERT_TRUE(zone.has_value());
  const ZonePoint inside{2.3, 0.0};
  const auto entry = go2_nav::shared_entry_point(
    *zone, {{"go2_1", inside}, {"go2_2", {5.0, 0.0}}}, "go2_2", 0.35, 0.7, 1.2);
  ASSERT_TRUE(entry.has_value());
  EXPECT_GE(std::hypot(entry->x - inside.x, entry->y - inside.y), 1.2 - 1e-6);
}

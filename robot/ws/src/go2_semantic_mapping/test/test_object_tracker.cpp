// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include "go2_semantic_mapping/object_tracker.hpp"

using go2_semantic_mapping::Category;
using go2_semantic_mapping::Detection;
using go2_semantic_mapping::ObjectTracker;
using go2_semantic_mapping::Point2D;
using go2_semantic_mapping::TrackedObject;

namespace
{

constexpr double MERGE_RADIUS = 1.0;
constexpr int MIN_OBSERVATIONS = 2;
constexpr double MAX_MISS_RATIO = 2.0;
constexpr double TOLERANCE = 1e-9;
constexpr int MANY_FRAMES = 10;

ObjectTracker make_tracker()
{
  return ObjectTracker("go2_1", MERGE_RADIUS, MIN_OBSERVATIONS, MAX_MISS_RATIO);
}

bool always_in_view(const TrackedObject &)
{
  return true;
}

bool never_in_view(const TrackedObject &)
{
  return false;
}

void see(ObjectTracker & tracker, Category category, Point2D position, double confidence = 0.5)
{
  tracker.integrate({Detection{category, position, confidence}}, never_in_view);
}

void look_without_seeing(
  ObjectTracker & tracker, int frames,
  const ObjectTracker::ViewCheck & in_view)
{
  for (int frame = 0; frame < frames; ++frame) {
    tracker.integrate({}, in_view);
  }
}

}  // namespace

TEST(ObjectTracker, ConfirmsAnObjectOnlyAfterEnoughObservations)
{
  ObjectTracker tracker = make_tracker();

  see(tracker, Category::Crate, Point2D{3.0, 0.0}, 0.5);
  EXPECT_TRUE(tracker.confirmed().empty());

  see(tracker, Category::Crate, Point2D{3.2, 0.0}, 0.8);
  const auto confirmed = tracker.confirmed();

  ASSERT_EQ(confirmed.size(), 1U);
  EXPECT_NEAR(confirmed.front().position.x, 3.1, TOLERANCE);
  EXPECT_NEAR(confirmed.front().confidence, 0.8, TOLERANCE);
  EXPECT_EQ(confirmed.front().observations, 2);
}

TEST(ObjectTracker, KeepsDistantDetectionsApart)
{
  ObjectTracker tracker = make_tracker();

  for (int frame = 0; frame < MIN_OBSERVATIONS; ++frame) {
    tracker.integrate(
      {Detection{Category::Crate, Point2D{0.0, 0.0}, 0.5},
        Detection{Category::Crate, Point2D{0.0, 2.5}, 0.5}},
      never_in_view);
  }

  EXPECT_EQ(tracker.confirmed().size(), 2U);
}

TEST(ObjectTracker, ForgetsAGhostTheCameraKeepsMissing)
{
  ObjectTracker tracker = make_tracker();
  see(tracker, Category::Hazard, Point2D{3.0, 0.0});
  see(tracker, Category::Hazard, Point2D{3.0, 0.0});
  ASSERT_EQ(tracker.confirmed().size(), 1U);

  look_without_seeing(tracker, MANY_FRAMES, always_in_view);

  EXPECT_TRUE(tracker.confirmed().empty());
  see(tracker, Category::Hazard, Point2D{3.0, 0.0});
  EXPECT_TRUE(tracker.confirmed().empty());
}

TEST(ObjectTracker, KeepsAnObjectThroughOccasionalMisses)
{
  ObjectTracker tracker = make_tracker();
  see(tracker, Category::Pillar, Point2D{2.0, 1.0});
  see(tracker, Category::Pillar, Point2D{2.0, 1.0});

  look_without_seeing(tracker, MIN_OBSERVATIONS, always_in_view);

  ASSERT_EQ(tracker.confirmed().size(), 1U);
  EXPECT_EQ(tracker.confirmed().front().misses, MIN_OBSERVATIONS);
}

TEST(ObjectTracker, CountsNoMissWhereTheCameraCannotSee)
{
  ObjectTracker tracker = make_tracker();
  see(tracker, Category::Pillar, Point2D{2.0, 1.0});
  see(tracker, Category::Pillar, Point2D{2.0, 1.0});

  look_without_seeing(tracker, MANY_FRAMES, never_in_view);

  ASSERT_EQ(tracker.confirmed().size(), 1U);
  EXPECT_EQ(tracker.confirmed().front().misses, 0);
}

TEST(ObjectTracker, ReportsOneObjectReadAsTwoCategoriesOnce)
{
  ObjectTracker tracker = make_tracker();
  see(tracker, Category::Hazard, Point2D{1.0, 1.0});
  see(tracker, Category::Hazard, Point2D{1.0, 1.0});
  see(tracker, Category::Hazard, Point2D{1.0, 1.0});
  see(tracker, Category::Pillar, Point2D{1.1, 1.0});
  see(tracker, Category::Pillar, Point2D{1.1, 1.0});

  const auto confirmed = tracker.confirmed();

  ASSERT_EQ(confirmed.size(), 1U);
  EXPECT_EQ(confirmed.front().category, Category::Hazard);
}

TEST(ObjectTracker, KeepsDifferentObjectsSideBySide)
{
  ObjectTracker tracker = make_tracker();
  for (int frame = 0; frame < MIN_OBSERVATIONS; ++frame) {
    tracker.integrate(
      {Detection{Category::Hazard, Point2D{1.0, 1.0}, 0.5},
        Detection{Category::Crate, Point2D{1.6, 1.0}, 0.5}},
      never_in_view);
  }

  EXPECT_EQ(tracker.confirmed().size(), 2U);
}

TEST(ObjectTracker, NamesObjectsAfterTheRobotAndCategory)
{
  ObjectTracker tracker = make_tracker();
  for (int frame = 0; frame < MIN_OBSERVATIONS; ++frame) {
    tracker.integrate(
      {Detection{Category::Pillar, Point2D{0.0, 0.0}, 0.5},
        Detection{Category::Pillar, Point2D{5.0, 0.0}, 0.5}},
      never_in_view);
  }

  const auto confirmed = tracker.confirmed();

  ASSERT_EQ(confirmed.size(), 2U);
  EXPECT_EQ(confirmed[0].id, "go2_1:pillar:1");
  EXPECT_EQ(confirmed[1].id, "go2_1:pillar:2");
}

TEST(ObjectTracker, ResetForgetsEverything)
{
  ObjectTracker tracker = make_tracker();
  see(tracker, Category::Hazard, Point2D{0.0, 0.0});
  see(tracker, Category::Hazard, Point2D{0.0, 0.0});

  tracker.reset();
  EXPECT_TRUE(tracker.confirmed().empty());

  see(tracker, Category::Hazard, Point2D{0.0, 0.0});
  see(tracker, Category::Hazard, Point2D{0.0, 0.0});
  ASSERT_EQ(tracker.confirmed().size(), 1U);
  EXPECT_EQ(tracker.confirmed().front().id, "go2_1:hazard:1");
}

TEST(ObjectTracker, KeepsAnObjectTheCameraOnlySometimesCatches)
{
  ObjectTracker tracker = make_tracker();
  for (int frame = 0; frame < MIN_OBSERVATIONS + 1; ++frame) {
    see(tracker, Category::Hazard, Point2D{3.0, 0.0});
  }

  // One sighting in four frames, ten times over.
  for (int round = 0; round < MANY_FRAMES; ++round) {
    see(tracker, Category::Hazard, Point2D{3.0, 0.0});
    look_without_seeing(tracker, 3, always_in_view);
  }

  ASSERT_EQ(tracker.confirmed().size(), 1U);
  EXPECT_EQ(tracker.confirmed().front().id, "go2_1:hazard:1");
}

TEST(ObjectTracker, TwoObjectsCloserThanTheMergeRadiusSeenTogetherStayTwo)
{
  ObjectTracker tracker = make_tracker();
  for (int frame = 0; frame < MIN_OBSERVATIONS; ++frame) {
    tracker.integrate(
      {Detection{Category::Pillar, Point2D{0.0, 0.0}, 0.5},
        Detection{Category::Pillar, Point2D{0.5, 0.0}, 0.5}},
      never_in_view);
  }

  const auto confirmed = tracker.confirmed();

  ASSERT_EQ(confirmed.size(), 2U);
  EXPECT_EQ(confirmed[0].observations, MIN_OBSERVATIONS);
  EXPECT_EQ(confirmed[1].observations, MIN_OBSERVATIONS);
}

TEST(ObjectTracker, ATieBetweenTwoReadingsOfOneObjectStillReportsOne)
{
  ObjectTracker tracker = make_tracker();
  for (int frame = 0; frame < MIN_OBSERVATIONS; ++frame) {
    tracker.integrate(
      {Detection{Category::Hazard, Point2D{1.0, 1.0}, 0.5},
        Detection{Category::Pillar, Point2D{1.1, 1.0}, 0.5}},
      never_in_view);
  }

  EXPECT_EQ(tracker.confirmed().size(), 1U);
}

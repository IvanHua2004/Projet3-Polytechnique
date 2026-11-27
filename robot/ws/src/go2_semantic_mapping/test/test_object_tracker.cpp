#include <gtest/gtest.h>

#include <string>

#include "go2_semantic_mapping/object_tracker.hpp"

using go2_semantic_mapping::Category;
using go2_semantic_mapping::ObjectTracker;
using go2_semantic_mapping::Point2D;

namespace
{

constexpr double MERGE_RADIUS = 1.0;
constexpr int MIN_OBSERVATIONS = 2;
constexpr double TOLERANCE = 1e-9;

ObjectTracker make_tracker()
{
  return ObjectTracker("go2_1", MERGE_RADIUS, MIN_OBSERVATIONS);
}

}  // namespace

TEST(ObjectTracker, ConfirmsAnObjectOnlyAfterEnoughObservations)
{
  ObjectTracker tracker = make_tracker();

  tracker.update(Category::Medkit, Point2D{3.0, 0.0}, 0.5);
  EXPECT_TRUE(tracker.confirmed().empty());

  tracker.update(Category::Medkit, Point2D{3.2, 0.0}, 0.8);
  const auto confirmed = tracker.confirmed();

  ASSERT_EQ(confirmed.size(), 1U);
  EXPECT_NEAR(confirmed.front().position.x, 3.1, TOLERANCE);
  EXPECT_NEAR(confirmed.front().confidence, 0.8, TOLERANCE);
  EXPECT_EQ(confirmed.front().observations, 2);
}

TEST(ObjectTracker, KeepsDistantDetectionsApart)
{
  ObjectTracker tracker = make_tracker();

  tracker.update(Category::Crate, Point2D{0.0, 0.0}, 0.5);
  tracker.update(Category::Crate, Point2D{0.0, 2.5}, 0.5);

  tracker.update(Category::Crate, Point2D{0.0, 0.0}, 0.5);
  tracker.update(Category::Crate, Point2D{0.0, 2.5}, 0.5);

  EXPECT_EQ(tracker.confirmed().size(), 2U);
}

TEST(ObjectTracker, NeverMergesDifferentCategories)
{
  ObjectTracker tracker = make_tracker();

  const auto & hazard = tracker.update(Category::Hazard, Point2D{1.0, 1.0}, 0.5);
  const std::string hazard_id = hazard.id;
  const auto & pillar = tracker.update(Category::Pillar, Point2D{1.0, 1.0}, 0.5);

  EXPECT_NE(hazard_id, pillar.id);
  EXPECT_EQ(pillar.observations, 1);
}

TEST(ObjectTracker, NamesObjectsAfterTheRobotAndCategory)
{
  ObjectTracker tracker = make_tracker();

  EXPECT_EQ(tracker.update(Category::Pillar, Point2D{0.0, 0.0}, 0.5).id, "go2_1:pillar:1");
  EXPECT_EQ(tracker.update(Category::Pillar, Point2D{5.0, 0.0}, 0.5).id, "go2_1:pillar:2");
}

TEST(ObjectTracker, ResetForgetsEverything)
{
  ObjectTracker tracker = make_tracker();
  tracker.update(Category::Hazard, Point2D{0.0, 0.0}, 0.5);
  tracker.update(Category::Hazard, Point2D{0.0, 0.0}, 0.5);

  tracker.reset();

  EXPECT_TRUE(tracker.confirmed().empty());
  EXPECT_EQ(tracker.update(Category::Hazard, Point2D{0.0, 0.0}, 0.5).id, "go2_1:hazard:1");
}

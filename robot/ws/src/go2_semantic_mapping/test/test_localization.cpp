// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "go2_semantic_mapping/localization.hpp"

using go2_semantic_mapping::Bearing;
using go2_semantic_mapping::blob_bearing;
using go2_semantic_mapping::distance_window;
using go2_semantic_mapping::DistanceWindow;
using go2_semantic_mapping::focal_length;
using go2_semantic_mapping::in_clear_view;
using go2_semantic_mapping::locate_from_camera;
using go2_semantic_mapping::normalize_angle;
using go2_semantic_mapping::Point2D;
using go2_semantic_mapping::Pose2D;
using go2_semantic_mapping::scan_points;
using go2_semantic_mapping::ScanGeometry;
using go2_semantic_mapping::SizeRule;
using go2_semantic_mapping::transform_point;
using go2_semantic_mapping::transform_points;
using go2_semantic_mapping::yaw_from_quaternion;

namespace
{

constexpr int BEAMS = 100;
constexpr int OBJECT_FIRST_BEAM = 45;
constexpr int OBJECT_LAST_BEAM = 55;
constexpr int CENTRE_BEAM = 50;
constexpr double WALL_RANGE = 6.0;
constexpr double OBJECT_RANGE = 2.5;
constexpr double NEAR_CLUTTER_RANGE = 0.8;
constexpr double CAMERA_OFFSET = 0.33;
constexpr double NARROW_HALF_WIDTH = 0.15;
constexpr double RADIUS = 0.3;
constexpr double TOLERANCE = 1e-9;
constexpr int IMAGE_WIDTH = 640;
constexpr double FOV = 1.367;
const DistanceWindow AROUND_THE_OBJECT{1.5, 4.0};
const Pose2D AT_ORIGIN{0.0, 0.0, 0.0};

const ScanGeometry HALF_TURN_SCAN{-M_PI / 2.0, M_PI / BEAMS, 0.1, 10.0};

std::vector<float> wall_ranges()
{
  return std::vector<float>(BEAMS, WALL_RANGE);
}

std::vector<Point2D> scan_with_object()
{
  std::vector<float> ranges = wall_ranges();
  for (int beam = OBJECT_FIRST_BEAM; beam <= OBJECT_LAST_BEAM; ++beam) {
    ranges[beam] = OBJECT_RANGE;
  }
  return scan_points(ranges, HALF_TURN_SCAN);
}

}  // namespace

TEST(Localization, NormalizeAngleWrapsIntoHalfTurns)
{
  EXPECT_NEAR(normalize_angle(3.0 * M_PI / 2.0), -M_PI / 2.0, TOLERANCE);
  EXPECT_NEAR(normalize_angle(-3.0 * M_PI / 2.0), M_PI / 2.0, TOLERANCE);
}

TEST(Localization, YawFromQuaternionReadsAQuarterTurn)
{
  const double half = M_PI / 4.0;

  EXPECT_NEAR(yaw_from_quaternion(0.0, 0.0, std::sin(half), std::cos(half)), M_PI / 2.0, TOLERANCE);
  EXPECT_NEAR(yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0, TOLERANCE);
}

TEST(Localization, FocalLengthSpansHalfTheImageOverHalfTheFieldOfView)
{
  EXPECT_NEAR(focal_length(IMAGE_WIDTH, M_PI / 2.0), IMAGE_WIDTH / 2.0, TOLERANCE);
}

TEST(Localization, BlobAtTheImageCentreIsStraightAhead)
{
  const Bearing bearing = blob_bearing(IMAGE_WIDTH / 2.0, 40.0, IMAGE_WIDTH);

  EXPECT_NEAR(bearing.center, 0.0, TOLERANCE);
  EXPECT_GT(bearing.half_width, 0.0);
}

TEST(Localization, BlobOnTheLeftOfTheImageIsOnTheLeftOfTheRobot)
{
  EXPECT_GT(blob_bearing(100.0, 40.0, IMAGE_WIDTH).center, 0.0);
  EXPECT_LT(blob_bearing(540.0, 40.0, IMAGE_WIDTH).center, 0.0);
}

TEST(Localization, DistanceWindowFollowsTheObjectsRealSize)
{
  const SizeRule half_to_one_metre_tall{0.5, 1.0, 0.0, 10.0, RADIUS};

  const DistanceWindow window = distance_window(10.0, 100.0, 400.0, half_to_one_metre_tall);

  EXPECT_NEAR(window.near, 2.0, TOLERANCE);
  EXPECT_NEAR(window.far, 4.0, TOLERANCE);
}

TEST(Localization, DistanceWindowIsEmptyForAnEmptyBlob)
{
  const DistanceWindow window = distance_window(0.0, 0.0, 400.0, SizeRule{0.5, 1.0, 0.1, 1.0, 0.1});

  EXPECT_GT(window.near, window.far);
}

TEST(Localization, ScanPointsSkipInvalidAndOutOfRangeReturns)
{
  const std::vector<float> ranges{
    std::numeric_limits<float>::infinity(), 0.05F, 2.0F, 50.0F,
    std::numeric_limits<float>::quiet_NaN()};
  const ScanGeometry geometry{0.0, 0.1, 0.1, 100.0};

  const auto points = scan_points(ranges, geometry);

  ASSERT_EQ(points.size(), 1U);
  EXPECT_NEAR(points.front().x, 2.0 * std::cos(0.2), TOLERANCE);
  EXPECT_NEAR(points.front().y, 2.0 * std::sin(0.2), TOLERANCE);
}

TEST(Localization, PlacesTheCentreBehindTheFaceTheLidarSees)
{
  const auto centre = locate_from_camera(
    {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, scan_with_object(),
    Pose2D{CAMERA_OFFSET, 0.0, 0.0});

  ASSERT_TRUE(centre.has_value());
  EXPECT_NEAR(centre->x, OBJECT_RANGE + RADIUS, 0.05);
  EXPECT_NEAR(centre->y, 0.0, TOLERANCE);
}

TEST(Localization, FindsAThinObjectInFrontOfAWall)
{
  std::vector<float> ranges = wall_ranges();
  ranges[CENTRE_BEAM] = OBJECT_RANGE;

  const auto centre = locate_from_camera(
    {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, scan_points(ranges, HALF_TURN_SCAN),
    AT_ORIGIN);

  ASSERT_TRUE(centre.has_value());
  EXPECT_NEAR(centre->x, OBJECT_RANGE + RADIUS, 0.05);
}

TEST(Localization, RefusesTheWallBehindAnObjectTheLidarMisses)
{
  EXPECT_FALSE(
    locate_from_camera(
      {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS,
      scan_points(wall_ranges(), HALF_TURN_SCAN), AT_ORIGIN));
}

TEST(Localization, RefusesAWallThatFitsTheWindow)
{
  const std::vector<float> wall_in_the_window(BEAMS, 3.0F);

  EXPECT_FALSE(
    locate_from_camera(
      {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS,
      scan_points(wall_in_the_window, HALF_TURN_SCAN), AT_ORIGIN));
}

TEST(Localization, FindsAnObjectWithOpenSpaceBesideIt)
{
  std::vector<float> ranges(BEAMS, std::numeric_limits<float>::infinity());
  ranges[CENTRE_BEAM] = OBJECT_RANGE;

  EXPECT_TRUE(
    locate_from_camera(
      {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, scan_points(ranges, HALF_TURN_SCAN),
      AT_ORIGIN));
}

TEST(Localization, SkipsReturnsNearerThanTheObjectCouldBe)
{
  std::vector<float> ranges = wall_ranges();
  ranges[CENTRE_BEAM - 1] = NEAR_CLUTTER_RANGE;
  ranges[CENTRE_BEAM] = OBJECT_RANGE;

  const auto centre = locate_from_camera(
    {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, scan_points(ranges, HALF_TURN_SCAN),
    AT_ORIGIN);

  ASSERT_TRUE(centre.has_value());
  EXPECT_NEAR(centre->x, OBJECT_RANGE + RADIUS, 0.05);
}

TEST(Localization, FollowsTheCameraHeading)
{
  EXPECT_FALSE(
    locate_from_camera(
      {0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, scan_with_object(),
      Pose2D{0.0, 0.0, M_PI}));
}

TEST(Localization, ReturnsNothingWithoutReturnsInTheBearing)
{
  EXPECT_FALSE(locate_from_camera({0.0, NARROW_HALF_WIDTH}, AROUND_THE_OBJECT, RADIUS, {},
    AT_ORIGIN));
}

TEST(Localization, ObjectAheadWithNothingInFrontIsInClearView)
{
  EXPECT_TRUE(
    in_clear_view(
      Point2D{OBJECT_RANGE, 0.0}, RADIUS, AT_ORIGIN, FOV,
    scan_points(wall_ranges(), HALF_TURN_SCAN)));
}

TEST(Localization, ObjectBehindANearerReturnIsHidden)
{
  std::vector<float> ranges = wall_ranges();
  ranges[CENTRE_BEAM] = NEAR_CLUTTER_RANGE;

  EXPECT_FALSE(
    in_clear_view(
      Point2D{OBJECT_RANGE, 0.0}, RADIUS, AT_ORIGIN, FOV, scan_points(ranges, HALF_TURN_SCAN)));
}

TEST(Localization, ObjectBehindTheCameraOrTooFarOrTooNearIsNotInView)
{
  EXPECT_FALSE(in_clear_view(Point2D{-OBJECT_RANGE, 0.0}, RADIUS, AT_ORIGIN, FOV, {}));
  EXPECT_FALSE(in_clear_view(Point2D{WALL_RANGE, 0.0}, RADIUS, AT_ORIGIN, FOV, {}));
  EXPECT_FALSE(in_clear_view(Point2D{NEAR_CLUTTER_RANGE, 0.0}, RADIUS, AT_ORIGIN, FOV, {}));
}

TEST(Localization, TransformPointRotatesThenTranslates)
{
  const Point2D point = transform_point(Pose2D{1.0, 2.0, M_PI / 2.0}, Point2D{1.0, 0.0});

  EXPECT_NEAR(point.x, 1.0, TOLERANCE);
  EXPECT_NEAR(point.y, 3.0, TOLERANCE);
}

TEST(Localization, TransformPointsMovesEveryPoint)
{
  const auto points = transform_points(Pose2D{1.0, 0.0, 0.0}, {{0.0, 0.0}, {1.0, 1.0}});

  ASSERT_EQ(points.size(), 2U);
  EXPECT_NEAR(points[0].x, 1.0, TOLERANCE);
  EXPECT_NEAR(points[1].x, 2.0, TOLERANCE);
  EXPECT_NEAR(points[1].y, 1.0, TOLERANCE);
}

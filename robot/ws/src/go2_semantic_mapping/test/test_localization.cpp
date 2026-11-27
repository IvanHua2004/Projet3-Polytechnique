#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "go2_semantic_mapping/localization.hpp"

using go2_semantic_mapping::Bearing;
using go2_semantic_mapping::blob_bearing;
using go2_semantic_mapping::locate_from_camera;
using go2_semantic_mapping::normalize_angle;
using go2_semantic_mapping::Point2D;
using go2_semantic_mapping::Pose2D;
using go2_semantic_mapping::scan_points;
using go2_semantic_mapping::ScanGeometry;
using go2_semantic_mapping::transform_point;
using go2_semantic_mapping::yaw_from_quaternion;

namespace
{

constexpr int BEAMS = 100;
constexpr int OBJECT_FIRST_BEAM = 45;
constexpr int OBJECT_LAST_BEAM = 55;
constexpr double WALL_RANGE = 6.0;
constexpr double OBJECT_RANGE = 2.5;
constexpr double CAMERA_OFFSET = 0.33;
constexpr double NARROW_HALF_WIDTH = 0.15;
constexpr double TOLERANCE = 1e-9;
constexpr int IMAGE_WIDTH = 640;

const ScanGeometry HALF_TURN_SCAN{-M_PI / 2.0, M_PI / BEAMS, 0.1, 10.0};

std::vector<Point2D> scan_with_object()
{
  std::vector<float> ranges(BEAMS, WALL_RANGE);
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

TEST(Localization, MeasuresFromTheCameraRatherThanTheScanOrigin)
{
  const auto hit = locate_from_camera(
    {0.0, NARROW_HALF_WIDTH}, scan_with_object(), Pose2D{CAMERA_OFFSET, 0.0, 0.0});

  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->x, OBJECT_RANGE, 0.05);
  EXPECT_NEAR(hit->y, 0.0, 0.1);
}

TEST(Localization, FollowsTheCameraHeading)
{
  const auto hit = locate_from_camera(
    {0.0, NARROW_HALF_WIDTH}, scan_with_object(), Pose2D{0.0, 0.0, M_PI});

  EXPECT_FALSE(hit.has_value());
}

TEST(Localization, ReturnsNothingWithoutReturnsInTheBearing)
{
  EXPECT_FALSE(locate_from_camera({0.0, NARROW_HALF_WIDTH}, {}, Pose2D{0.0, 0.0, 0.0}));
}

TEST(Localization, TransformPointRotatesThenTranslates)
{
  const Point2D point = transform_point(Pose2D{1.0, 2.0, M_PI / 2.0}, Point2D{1.0, 0.0});

  EXPECT_NEAR(point.x, 1.0, TOLERANCE);
  EXPECT_NEAR(point.y, 3.0, TOLERANCE);
}

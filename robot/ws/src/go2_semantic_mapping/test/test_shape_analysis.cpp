// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <vector>

#include <opencv2/imgproc.hpp>

#include "go2_semantic_mapping/shape_analysis.hpp"

using go2_semantic_mapping::CARDBOARD_SHAPE;
using go2_semantic_mapping::CONE_SHAPE;
using go2_semantic_mapping::EXTINGUISHER_SHAPE;
using go2_semantic_mapping::group_pieces;
using go2_semantic_mapping::matches_shape;
using go2_semantic_mapping::measure_shape;
using go2_semantic_mapping::touches_border;

namespace
{

constexpr double TOLERANCE = 0.05;

cv::Mat filled(int width, int height)
{
  return cv::Mat(height, width, CV_8UC1, cv::Scalar(255));
}

cv::Mat triangle(int width, int height)
{
  cv::Mat mask = cv::Mat::zeros(height, width, CV_8UC1);
  const std::vector<cv::Point> corners{{width / 2, 0}, {width - 1, height - 1}, {0, height - 1}};
  cv::fillConvexPoly(mask, corners, cv::Scalar(255));
  return mask;
}

}  // namespace

TEST(ShapeAnalysis, StacksTheBandsOfAConeIntoOneObject)
{
  const std::vector<cv::Rect> bands{{150, 10, 16, 14}, {143, 53, 33, 37}, {134, 123, 51, 26}};

  const auto groups = group_pieces(bands);

  ASSERT_EQ(groups.size(), 1U);
  EXPECT_EQ(groups.front().size(), 3U);
}

TEST(ShapeAnalysis, JoinsTheHalvesOfAnExtinguisherSideBySide)
{
  const std::vector<cv::Rect> halves{{63, 111, 11, 46}, {74, 114, 7, 43}};

  EXPECT_EQ(group_pieces(halves).size(), 1U);
}

TEST(ShapeAnalysis, KeepsDistantPiecesApart)
{
  const std::vector<cv::Rect> pieces{{10, 100, 20, 40}, {200, 100, 20, 40}, {100, 10, 20, 20}};

  EXPECT_EQ(group_pieces(pieces).size(), 3U);
}

TEST(ShapeAnalysis, MeasuresARectangle)
{
  const auto measures = measure_shape(filled(40, 120));

  EXPECT_NEAR(measures.aspect, 3.0, TOLERANCE);
  EXPECT_NEAR(measures.taper, 1.0, TOLERANCE);
  EXPECT_NEAR(measures.fill, 1.0, TOLERANCE);
}

TEST(ShapeAnalysis, MeasuresATriangleNarrowingUpwards)
{
  const auto measures = measure_shape(triangle(100, 200));

  EXPECT_NEAR(measures.aspect, 2.0, TOLERANCE);
  EXPECT_LT(measures.taper, 0.4);
  EXPECT_NEAR(measures.fill, 0.5, 2 * TOLERANCE);
}

TEST(ShapeAnalysis, MeasuresTheEmptyBandsAcrossAnObject)
{
  cv::Mat striped = filled(40, 100);
  striped.rowRange(30, 40).setTo(0);
  striped.rowRange(60, 70).setTo(0);

  EXPECT_NEAR(measure_shape(striped).gaps, 0.2, TOLERANCE);
  EXPECT_NEAR(measure_shape(filled(40, 100)).gaps, 0.0, TOLERANCE);
  EXPECT_NEAR(measure_shape(triangle(100, 200)).gaps, 0.0, TOLERANCE);
}

TEST(ShapeAnalysis, OnlyTheCardboardRejectsAStripedSilhouette)
{
  cv::Mat striped_box = filled(100, 90);
  cv::Mat striped_cone = triangle(100, 250);
  striped_box.rowRange(30, 38).setTo(0);
  striped_cone.rowRange(70, 100).setTo(0);
  striped_cone.rowRange(140, 170).setTo(0);

  EXPECT_FALSE(matches_shape(measure_shape(striped_box), CARDBOARD_SHAPE));
  EXPECT_TRUE(matches_shape(measure_shape(filled(100, 90)), CARDBOARD_SHAPE));
  EXPECT_TRUE(matches_shape(measure_shape(striped_cone), CONE_SHAPE));
}

TEST(ShapeAnalysis, EachObjectAcceptsItsOwnSilhouetteOnly)
{
  const auto tall_rectangle = measure_shape(filled(40, 110));
  const auto cone = measure_shape(triangle(100, 250));
  const auto wide_rectangle = measure_shape(filled(200, 70));

  EXPECT_TRUE(matches_shape(tall_rectangle, EXTINGUISHER_SHAPE));
  EXPECT_FALSE(matches_shape(cone, EXTINGUISHER_SHAPE));
  EXPECT_FALSE(matches_shape(wide_rectangle, EXTINGUISHER_SHAPE));

  EXPECT_TRUE(matches_shape(cone, CONE_SHAPE));
  EXPECT_FALSE(matches_shape(tall_rectangle, CONE_SHAPE));
  EXPECT_FALSE(matches_shape(wide_rectangle, CONE_SHAPE));

  EXPECT_TRUE(matches_shape(wide_rectangle, CARDBOARD_SHAPE));
  EXPECT_FALSE(matches_shape(tall_rectangle, CARDBOARD_SHAPE));
  EXPECT_FALSE(matches_shape(measure_shape(triangle(200, 70)), CARDBOARD_SHAPE));
}

TEST(ShapeAnalysis, FlagsBoxesCutByTheImageBorder)
{
  const cv::Size image(320, 240);

  EXPECT_TRUE(touches_border({0, 50, 30, 60}, image));
  EXPECT_TRUE(touches_border({290, 50, 30, 60}, image));
  EXPECT_FALSE(touches_border({100, 50, 30, 60}, image));
}

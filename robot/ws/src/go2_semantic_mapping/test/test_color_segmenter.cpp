// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "go2_semantic_mapping/color_segmenter.hpp"

using go2_semantic_mapping::Blob;
using go2_semantic_mapping::Category;
using go2_semantic_mapping::segment;

namespace
{

constexpr int WIDTH = 640;
constexpr int HEIGHT = 480;
const cv::Scalar WALL_GREY(158, 148, 140);
const cv::Scalar CONE_STRIPE_WHITE(235, 235, 235);

cv::Scalar hsv_colour(int hue, int saturation, int value)
{
  cv::Mat pixel(1, 1, CV_8UC3, cv::Scalar(hue, saturation, value));
  cv::cvtColor(pixel, pixel, cv::COLOR_HSV2BGR);
  const auto bgr = pixel.at<cv::Vec3b>(0, 0);
  return cv::Scalar(bgr[0], bgr[1], bgr[2]);
}

const cv::Scalar EXTINGUISHER_RED = hsv_colour(1, 234, 40);
const cv::Scalar EXTINGUISHER_MAGENTA_RED = hsv_colour(172, 230, 60);
const cv::Scalar CONE_ORANGE = hsv_colour(6, 245, 90);
const cv::Scalar CARDBOARD_BROWN = hsv_colour(19, 157, 64);
// Between the cone's measured hue (6-7) and the cardboard's (19-20): a sunlit
// cone face lands here.
const cv::Scalar SUNLIT_CONE_ORANGE = hsv_colour(12, 230, 160);
// A shadow with an orange cast: too dark for its hue to mean anything.
const cv::Scalar DARK_ORANGE_SHADOW = hsv_colour(6, 245, 30);

cv::Mat wall_image()
{
  return cv::Mat(HEIGHT, WIDTH, CV_8UC3, WALL_GREY);
}

void paint(cv::Mat & image, const cv::Rect & area, const cv::Scalar & colour)
{
  cv::rectangle(image, area, colour, cv::FILLED);
}

void paint_cone(cv::Mat & image, int center_x, int top, int width, int height, bool striped)
{
  const std::vector<cv::Point> corners{
    {center_x, top}, {center_x + width / 2, top + height}, {center_x - width / 2, top + height}};
  cv::fillConvexPoly(image, corners, CONE_ORANGE);
  if (striped) {
    paint(image, cv::Rect(center_x - width / 2, top + height / 4, width, height / 8),
        CONE_STRIPE_WHITE);
    paint(image, cv::Rect(center_x - width / 2, top + height / 2, width, height / 8),
        CONE_STRIPE_WHITE);
  }
}

std::set<Category> categories_of(const std::vector<Blob> & blobs)
{
  std::set<Category> categories;
  for (const auto & blob : blobs) {
    categories.insert(blob.category);
  }
  return categories;
}

}  // namespace

TEST(ColorSegmenter, IgnoresGreyWallsAndFloor)
{
  EXPECT_TRUE(segment(wall_image()).empty());
}

TEST(ColorSegmenter, RecognisesEachObjectByColourAndShape)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(60, 200, 40, 110), EXTINGUISHER_RED);
  paint_cone(image, 280, 80, 110, 240, false);
  paint(image, cv::Rect(420, 240, 180, 70), CARDBOARD_BROWN);

  const auto blobs = segment(image);

  EXPECT_EQ(blobs.size(), 3U);
  EXPECT_EQ(
    categories_of(blobs),
    (std::set<Category>{Category::Hazard, Category::Pillar, Category::Crate}));
}

TEST(ColorSegmenter, JoinsAStripedConeIntoOneObject)
{
  cv::Mat image = wall_image();
  paint_cone(image, 320, 60, 120, 300, true);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_EQ(blobs.front().category, Category::Pillar);
  EXPECT_NEAR(blobs.front().center_x, 320.0, 4.0);
}

TEST(ColorSegmenter, ReportsTheBlobHeightInTheOriginalImageScale)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(300, 150, 40, 120), EXTINGUISHER_RED);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_NEAR(blobs.front().height, 120.0, 4.0);
}

TEST(ColorSegmenter, FindsAConeWhoseOrangeLiesBetweenTheConeAndCardboardHues)
{
  cv::Mat image = wall_image();
  const std::vector<cv::Point> corners{{320, 60}, {380, 360}, {260, 360}};
  cv::fillConvexPoly(image, corners, SUNLIT_CONE_ORANGE);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_EQ(blobs.front().category, Category::Pillar);
}

TEST(ColorSegmenter, IgnoresDarkShadowsWithAConeHue)
{
  cv::Mat image = wall_image();
  const std::vector<cv::Point> corners{{320, 60}, {380, 360}, {260, 360}};
  cv::fillConvexPoly(image, corners, DARK_ORANGE_SHADOW);

  EXPECT_TRUE(segment(image).empty());
}

TEST(ColorSegmenter, RecognisesRedOnBothSidesOfTheHueWheel)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(300, 150, 40, 120), EXTINGUISHER_MAGENTA_RED);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_EQ(blobs.front().category, Category::Hazard);
}

TEST(ColorSegmenter, RejectsTheRightColourWithTheWrongShape)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(40, 200, 160, 60), EXTINGUISHER_RED);
  paint(image, cv::Rect(240, 150, 100, 100), CONE_ORANGE);
  const std::vector<cv::Point> brown_triangle{{500, 150}, {560, 300}, {440, 300}};
  cv::fillConvexPoly(image, brown_triangle, CARDBOARD_BROWN);

  EXPECT_TRUE(segment(image).empty());
}

TEST(ColorSegmenter, IgnoresObjectsCutByTheImageBorder)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(500, 240, 140, 70), CARDBOARD_BROWN);

  EXPECT_TRUE(segment(image).empty());
}

TEST(ColorSegmenter, DropsSpecksSmallerThanTheMinimumArea)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(100, 100, 4, 4), CONE_ORANGE);

  EXPECT_TRUE(segment(image).empty());
}

TEST(ColorSegmenter, ReportsPositionsInTheOriginalImageScale)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(360, 240, 160, 60), CARDBOARD_BROWN);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_NEAR(blobs.front().center_x, 440.0, 4.0);
  EXPECT_NEAR(blobs.front().width, 160.0, 6.0);
  EXPECT_GT(blobs.front().confidence, 0.0);
  EXPECT_LE(blobs.front().confidence, 1.0);
}

TEST(ColorSegmenter, SeparatesTwoObjectsOfTheSameCategory)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(60, 200, 40, 110), EXTINGUISHER_RED);
  paint(image, cv::Rect(520, 200, 40, 110), EXTINGUISHER_RED);

  const auto blobs = segment(image);

  EXPECT_EQ(blobs.size(), 2U);
  EXPECT_TRUE(
    std::all_of(
      blobs.begin(), blobs.end(),
      [](const Blob & blob) {return blob.category == Category::Hazard;}));
}

TEST(ColorSegmenter, RejectsImagesThatAreNotBgr)
{
  EXPECT_TRUE(segment(cv::Mat()).empty());
  EXPECT_TRUE(segment(cv::Mat(HEIGHT, WIDTH, CV_8UC1, cv::Scalar(0))).empty());
}

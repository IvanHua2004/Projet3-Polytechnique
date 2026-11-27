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
const cv::Scalar HAZARD_RED(30, 30, 230);
const cv::Scalar HAZARD_MAGENTA_RED(60, 20, 230);
const cv::Scalar PILLAR_ORANGE(38, 140, 230);
const cv::Scalar MEDKIT_GREEN(76, 190, 38);
const cv::Scalar CRATE_BLUE(217, 102, 38);

cv::Mat wall_image()
{
  return cv::Mat(HEIGHT, WIDTH, CV_8UC3, WALL_GREY);
}

void paint(cv::Mat & image, const cv::Rect & area, const cv::Scalar & colour)
{
  cv::rectangle(image, area, colour, cv::FILLED);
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

TEST(ColorSegmenter, RecognisesEachCategory)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(20, 100, 100, 150), HAZARD_RED);
  paint(image, cv::Rect(160, 100, 100, 150), PILLAR_ORANGE);
  paint(image, cv::Rect(300, 100, 100, 150), MEDKIT_GREEN);
  paint(image, cv::Rect(440, 100, 100, 150), CRATE_BLUE);

  const auto blobs = segment(image);

  EXPECT_EQ(blobs.size(), 4U);
  EXPECT_EQ(
    categories_of(blobs),
    (std::set<Category>{Category::Hazard, Category::Pillar, Category::Medkit, Category::Crate}));
}

TEST(ColorSegmenter, RecognisesRedOnBothSidesOfTheHueWheel)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(300, 100, 100, 150), HAZARD_MAGENTA_RED);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_EQ(blobs.front().category, Category::Hazard);
}

TEST(ColorSegmenter, DropsSpecksSmallerThanTheMinimumArea)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(100, 100, 4, 4), MEDKIT_GREEN);

  EXPECT_TRUE(segment(image).empty());
}

TEST(ColorSegmenter, ReportsPositionsInTheOriginalImageScale)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(400, 100, 80, 150), CRATE_BLUE);

  const auto blobs = segment(image);

  ASSERT_EQ(blobs.size(), 1U);
  EXPECT_NEAR(blobs.front().center_x, 440.0, 2.0);
  EXPECT_NEAR(blobs.front().width, 80.0, 4.0);
  EXPECT_GT(blobs.front().confidence, 0.0);
  EXPECT_LE(blobs.front().confidence, 1.0);
}

TEST(ColorSegmenter, SeparatesTwoObjectsOfTheSameCategory)
{
  cv::Mat image = wall_image();
  paint(image, cv::Rect(40, 100, 80, 150), PILLAR_ORANGE);
  paint(image, cv::Rect(500, 100, 80, 150), PILLAR_ORANGE);

  const auto blobs = segment(image);

  EXPECT_EQ(blobs.size(), 2U);
  EXPECT_TRUE(
    std::all_of(
      blobs.begin(), blobs.end(),
      [](const Blob & blob) {return blob.category == Category::Pillar;}));
}

TEST(ColorSegmenter, RejectsImagesThatAreNotBgr)
{
  EXPECT_TRUE(segment(cv::Mat()).empty());
  EXPECT_TRUE(segment(cv::Mat(HEIGHT, WIDTH, CV_8UC1, cv::Scalar(0))).empty());
}

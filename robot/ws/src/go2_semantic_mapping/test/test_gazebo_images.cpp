// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "go2_semantic_mapping/color_segmenter.hpp"
#include "go2_semantic_mapping/localization.hpp"

using go2_semantic_mapping::Category;
using go2_semantic_mapping::segment;

namespace
{

std::map<Category, int> count_by_category(const std::string & file)
{
  const cv::Mat image = cv::imread(std::string(TEST_DATA_DIR) + "/" + file, cv::IMREAD_COLOR);
  EXPECT_FALSE(image.empty()) << file;
  std::map<Category, int> counts;
  for (const auto & blob : segment(image)) {
    ++counts[blob.category];
  }
  return counts;
}

}  // namespace

TEST(GazeboImages, FindsEachObjectOnceAtMidRange)
{
  const auto counts = count_by_category("gazebo_mid.png");

  EXPECT_EQ(counts, (std::map<Category, int>{
    {Category::Hazard, 1}, {Category::Pillar, 1}, {Category::Crate, 1}}));
}

TEST(GazeboImages, FindsEachObjectOnceFarAway)
{
  const auto counts = count_by_category("gazebo_far.png");

  EXPECT_EQ(counts, (std::map<Category, int>{
    {Category::Hazard, 1}, {Category::Pillar, 1}, {Category::Crate, 1}}));
}

TEST(GazeboImages, SkipsTheCardboardCutByTheBorderUpClose)
{
  const auto counts = count_by_category("gazebo_near.png");

  EXPECT_EQ(counts, (std::map<Category, int>{{Category::Hazard, 1}, {Category::Pillar, 1}}));
}

// Rendered by Gazebo from 0.26 m up, the Go2's camera height, in front of a
// grey wall 3 m behind the model: go2_sim_world's variants and look-alikes.
namespace
{

std::vector<go2_semantic_mapping::Blob> blobs_in(const std::string & file)
{
  const cv::Mat image = cv::imread(std::string(TEST_DATA_DIR) + "/" + file, cv::IMREAD_COLOR);
  EXPECT_FALSE(image.empty()) << file;
  return segment(image);
}

// The one blob of an object of interest, and whether its size allows the true range.
void expect_found(const std::string & file, Category category, double range)
{
  const auto blobs = blobs_in(file);
  ASSERT_EQ(blobs.size(), 1U) << file;
  EXPECT_EQ(blobs.front().category, category) << file;
  const auto window = go2_semantic_mapping::distance_window(
    blobs.front().width, blobs.front().height, go2_semantic_mapping::focal_length(640),
    go2_semantic_mapping::definition_of(category).size);
  EXPECT_LE(window.near, range) << file;
  EXPECT_GE(window.far, range) << file;
}

}  // namespace

TEST(GazeboImages, FindsEachVariantAndItsRange)
{
  expect_found("gazebo_extinguisher_large_2_5m.png", Category::Hazard, 2.4);
  expect_found("gazebo_cone_small_4m.png", Category::Pillar, 3.9);
  expect_found("gazebo_box_tall_2_5m.png", Category::Crate, 2.2);
  expect_found("gazebo_box_cube_4m.png", Category::Crate, 3.75);
}

TEST(GazeboImages, TakesNoLookAlikeForAnObjectOfInterest)
{
  for (const char * file : {"gazebo_chair_red_2_5m.png", "gazebo_chair_wood_2_5m.png",
      "gazebo_traffic_barrel_2_5m.png", "gazebo_trash_bin_2_5m.png"})
  {
    EXPECT_TRUE(blobs_in(file).empty()) << file;
  }
}

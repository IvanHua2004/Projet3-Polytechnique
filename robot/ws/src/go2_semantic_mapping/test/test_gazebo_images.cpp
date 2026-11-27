#include <gtest/gtest.h>

#include <map>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "go2_semantic_mapping/color_segmenter.hpp"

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

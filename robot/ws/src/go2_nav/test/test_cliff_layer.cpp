// Copyright 2026 INF3995-102
#include <gtest/gtest.h>
#include <tf2_ros/buffer.h>

#include <memory>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "go2_nav/cliff_layer.hpp"

namespace
{
sensor_msgs::msg::PointCloud2::ConstSharedPtr edges(
  const std::vector<std::pair<float, float>> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  for (const auto & [px, py] : points) {
    *x = px;
    *y = py;
    *z = 0.3F;
    ++x;
    ++y;
    ++z;
  }
  return std::make_shared<const sensor_msgs::msg::PointCloud2>(std::move(cloud));
}

class CliffLayerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // A 10 m square costmap centred on the map's origin, with the layer in it.
  void make(double keep_beyond)
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>(
      "cliff_layer_test", "",
      rclcpp::NodeOptions().parameter_overrides({{"cliff_layer.keep_beyond", keep_beyond}}));
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    costmap_->resizeMap(200, 200, 0.05, -5.0, -5.0);
    layer_ = std::make_shared<go2_nav::CliffLayer>();
    layer_->initialize(costmap_.get(), "cliff_layer", tf_.get(), node_, nullptr);
    costmap_->addPlugin(layer_);
  }

  unsigned char cost(double x, double y)
  {
    unsigned int mx = 0;
    unsigned int my = 0;
    EXPECT_TRUE(costmap_->getCostmap()->worldToMap(x, y, mx, my));
    return costmap_->getCostmap()->getCost(mx, my);
  }

  std::shared_ptr<nav2_util::LifecycleNode> node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> costmap_;
  std::shared_ptr<go2_nav::CliffLayer> layer_;
};

TEST_F(CliffLayerTest, ClearsAnEdgeCliffGuardLetsGoOf)
{
  make(0.0);
  layer_->on_edges(edges({{1.02F, 0.02F}}));
  costmap_->updateMap(0.0, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::LETHAL_OBSTACLE);

  // An edge cliff_guard clears (a false one) leaves the costmap.
  layer_->on_edges(edges({}));
  costmap_->updateMap(0.0, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(CliffLayerTest, KeepsAnEdgeLetGoOfOnlyFarFromTheRobot)
{
  make(2.5);
  layer_->on_edges(edges({{1.02F, 0.02F}}));
  costmap_->updateMap(0.0, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::LETHAL_OBSTACLE);

  // Forgotten by cliff_guard far from the robot: kept.
  layer_->on_edges(edges({}));
  costmap_->updateMap(4.0, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::LETHAL_OBSTACLE);

  // Back within keep_beyond without cliff_guard reporting it: cleared.
  costmap_->updateMap(0.5, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(CliffLayerTest, MarksOnlyWhatIsSentNow)
{
  make(0.0);
  layer_->on_edges(edges({{1.02F, 0.02F}}));
  costmap_->updateMap(0.0, 0.0, 0.0);
  layer_->on_edges(edges({{-1.02F, 0.02F}}));
  costmap_->updateMap(0.0, 0.0, 0.0);
  EXPECT_EQ(cost(1.02, 0.02), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(-1.02, 0.02), nav2_costmap_2d::LETHAL_OBSTACLE);
}
}  // namespace

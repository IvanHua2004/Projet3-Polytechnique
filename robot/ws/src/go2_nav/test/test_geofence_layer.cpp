// Copyright 2026 INF3995-102
#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/geofence_layer.hpp"

namespace
{
constexpr unsigned char COST_WHILE_OUTSIDE = 200;
constexpr double ROBOT_RADIUS = 0.35;

geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone(
  const std::vector<std::pair<float, float>> & vertices, const std::string & frame = "map")
{
  geometry_msgs::msg::PolygonStamped message;
  message.header.frame_id = frame;
  for (const auto & [x, y] : vertices) {
    geometry_msgs::msg::Point32 point;
    point.x = x;
    point.y = y;
    message.polygon.points.push_back(point);
  }
  return std::make_shared<const geometry_msgs::msg::PolygonStamped>(std::move(message));
}

// x from -1 to 2, y from -1 to 1.5, in the map frame.
geometry_msgs::msg::PolygonStamped::ConstSharedPtr rectangle()
{
  return zone({{-1.0F, -1.0F}, {2.0F, -1.0F}, {2.0F, 1.5F}, {-1.0F, 1.5F}});
}

class GeofenceLayerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // A 10 m square costmap centred on its frame's origin, with the layer in it.
  void make(const std::string & frame = "map", bool enabled = true)
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>(
      "geofence_layer_test", "",
      rclcpp::NodeOptions().parameter_overrides({{"geofence_layer.enabled", enabled}}));
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>(frame, false, false);
    costmap_->resizeMap(200, 200, 0.05, -5.0, -5.0);
    costmap_->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(ROBOT_RADIUS));
    layer_ = std::make_shared<go2_nav::GeofenceLayer>();
    layer_->initialize(costmap_.get(), "geofence_layer", tf_.get(), node_, nullptr);
    costmap_->addPlugin(layer_);
  }

  unsigned char cost(double x, double y)
  {
    unsigned int mx = 0;
    unsigned int my = 0;
    EXPECT_TRUE(costmap_->getCostmap()->worldToMap(x, y, mx, my));
    return costmap_->getCostmap()->getCost(mx, my);
  }

  bool blocked(double x, double y)
  {
    return cost(x, y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  }

  // The costmap's frame, x along the map's and turned by yaw.
  void place(double x, double yaw = 0.0)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = costmap_->getGlobalFrameID();
    transform.transform.translation.x = x;
    tf2::Quaternion rotation;
    rotation.setRPY(0.0, 0.0, yaw);
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    tf_->setTransform(transform, "test", true);
  }

  std::shared_ptr<nav2_util::LifecycleNode> node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> costmap_;
  std::shared_ptr<go2_nav::GeofenceLayer> layer_;
};

TEST_F(GeofenceLayerTest, OutsideIsBlockedOnceTheRobotIsInside)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_EQ(cost(0.5, 0.2), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(1.9, 1.4), nav2_costmap_2d::FREE_SPACE);
  // A band along the edge is lethal, for the inflation layer; beyond, inscribed.
  EXPECT_EQ(cost(2.05, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(0.0, -1.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(2.5, 0.0), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(cost(-4.0, 4.0), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(GeofenceLayerTest, OutsideIsPassableWhileTheRobotIsOutside)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(-3.0, 0.0, 0.0);
  EXPECT_EQ(cost(-3.0, 0.0), COST_WHILE_OUTSIDE);
  EXPECT_EQ(cost(0.5, 0.2), nav2_costmap_2d::FREE_SPACE);

  // Its whole body in: blocked.
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_TRUE(blocked(-3.0, 0.0));

  // Its centre still in, its body across the line: still blocked, for the escape recovery.
  costmap_->updateMap(-0.9, 0.0, 0.0);
  EXPECT_TRUE(blocked(-3.0, 0.0));

  // Its centre out: passable again, to come back in.
  costmap_->updateMap(-1.2, 0.0, 0.0);
  EXPECT_EQ(cost(-3.0, 0.0), COST_WHILE_OUTSIDE);
}

TEST_F(GeofenceLayerTest, ARobotAcrossTheLineOfANewZoneMayCrossIt)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(-0.9, 0.0, 0.0);
  EXPECT_EQ(cost(-3.0, 0.0), COST_WHILE_OUTSIDE);
}

TEST_F(GeofenceLayerTest, SlamMovingTheZoneIsNotANewZone)
{
  make("go2_1/odom");
  place(0.0);
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);

  // A correction moves the zone under a robot near its edge: still blocked.
  place(0.05);
  costmap_->updateMap(-0.8, 0.0, 0.0);
  EXPECT_TRUE(blocked(-3.0, 0.0));
}

TEST_F(GeofenceLayerTest, ClearsTheCostmapWhenTheZoneIsRemoved)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_TRUE(blocked(3.0, 0.0));

  layer_->on_zone(zone({}));
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_EQ(cost(3.0, 0.0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(GeofenceLayerTest, MovesWithANewZone)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  layer_->on_zone(zone({{-1.0F, -1.0F}, {4.0F, -1.0F}, {4.0F, 1.5F}, {-1.0F, 1.5F}}));
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_EQ(cost(3.0, 0.0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_TRUE(blocked(4.5, 0.0));
}

TEST_F(GeofenceLayerTest, PaintsOnlyInsideTheBounds)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  auto & master = *costmap_->getCostmap();
  master.resetMap(0, 0, 200, 200);
  // x from -3.5 to 2.5, y from -1.5 to 0.5.
  layer_->updateCosts(master, 30, 70, 150, 110);
  EXPECT_TRUE(blocked(-3.0, 0.0));
  EXPECT_EQ(cost(2.05, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_TRUE(blocked(0.0, -1.3));
  EXPECT_EQ(cost(0.5, 0.0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(2.6, 0.0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(0.0, 0.6), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(GeofenceLayerTest, RepaintsWhenTheMapGrows)
{
  make();
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  costmap_->resizeMap(240, 240, 0.05, -6.0, -6.0);
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_TRUE(blocked(-5.5, 0.0));
}

TEST_F(GeofenceLayerTest, PlacesTheZoneInTheCostmapsFrame)
{
  // Like a robot's own map, 2 m along the shared map's x and turned a quarter.
  make("go2_1/map");
  place(2.0, M_PI / 2.0);

  // x from 1.5 to 2.5 and y from 0.5 to 3.5 in the map: x from 0.5 to 3.5 and
  // y from -0.5 to 0.5 in the robot's map.
  layer_->on_zone(zone({{1.5F, 0.5F}, {2.5F, 0.5F}, {2.5F, 3.5F}, {1.5F, 3.5F}}));
  costmap_->updateMap(2.0, 0.0, 0.0);
  EXPECT_EQ(cost(3.0, 0.0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_TRUE(blocked(2.0, 0.8));
  EXPECT_TRUE(blocked(0.2, 0.0));
}

TEST_F(GeofenceLayerTest, LeavesTheCostmapAloneWithoutItsTransform)
{
  make("go2_1/map");
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_EQ(cost(3.0, 0.0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(GeofenceLayerTest, DoesNothingWhenDisabled)
{
  make("map", false);
  layer_->on_zone(rectangle());
  costmap_->updateMap(0.5, 0.2, 0.0);
  EXPECT_EQ(cost(3.0, 0.0), nav2_costmap_2d::FREE_SPACE);
}
}  // namespace

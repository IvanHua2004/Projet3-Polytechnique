// Copyright 2026 INF3995-102
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "state_manager_fixture.hpp"

namespace
{

sensor_msgs::msg::Imu::SharedPtr imu(double roll, double seconds)
{
  auto message = std::make_shared<sensor_msgs::msg::Imu>();
  message->orientation.x = std::sin(roll / 2.0);
  message->orientation.w = std::cos(roll / 2.0);
  message->header.stamp = rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
  return message;
}

}  // namespace

TEST_F(StateManagerTest, FallingOverEntersLatchedErrorWithItsReason)
{
  manager->imu_callback(imu(0.0, 10.0));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  // Tilted 69 degrees, but only for an instant: a stumble.
  manager->imu_callback(imu(1.2, 10.1));
  manager->imu_callback(imu(1.2, 10.3));
  manager->imu_callback(imu(0.0, 10.4));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  // Tilted for half a second: fallen.
  manager->imu_callback(imu(1.2, 11.0));
  manager->imu_callback(imu(1.2, 11.6));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_NE(manager->state_machine_.error_reason_.find("tombé"),
    std::string::npos) << manager->state_machine_.error_reason_;
  EXPECT_TRUE(manager->fall_detector_.reported());
}

// odom comes from a 2D filter: its orientation says nothing about a fall.
TEST_F(StateManagerTest, OdometryAloneNeverReportsAFall)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.orientation.x = std::sin(1.2 / 2.0);
  odom->pose.pose.orientation.w = std::cos(1.2 / 2.0);
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

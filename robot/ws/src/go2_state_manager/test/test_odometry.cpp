// Copyright 2026 INF3995-102
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, FallingOverEntersLatchedError)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  // Normal upright orientation (quaternion w=1.0)
  odom->pose.pose.orientation.w = 1.0;
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  // Severe tilt / fall: roll > 60 deg (1.05 rad) -> roll = 1.2 rad
  odom->pose.pose.orientation.x = std::sin(1.2 / 2.0);
  odom->pose.pose.orientation.w = std::cos(1.2 / 2.0);
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::ERROR);
}

TEST_F(StateManagerTest, MissionDistanceSumsMovesWhileExploring)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->twist.twist.linear.x = manager->moving_speed_threshold_ + 0.1;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.y = 4.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->mission_distance_, 7.0);
}

TEST_F(StateManagerTest, MissionDistanceIgnoresOdometryNoiseWhenStill)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();

  odom->pose.pose.position.x = 0.01;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->mission_distance_, 0.0);
}

TEST_F(StateManagerTest, MissionDistanceIgnoresMovesOutsideAMission)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->twist.twist.linear.x = manager->moving_speed_threshold_ + 0.1;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->mission_distance_, 0.0);
}

TEST_F(StateManagerTest, MissionDistanceIsKeptAfterTheMissionAndResetOnTheNextStart)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->twist.twist.linear.x = manager->moving_speed_threshold_ + 0.1;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->stop_mission());
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  EXPECT_DOUBLE_EQ(manager->mission_distance_, 2.0);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_DOUBLE_EQ(manager->mission_distance_, 0.0);
}

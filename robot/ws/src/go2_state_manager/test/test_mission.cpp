// Copyright 2026 INF3995-102
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, StartAndStopMissionTransitionStates)
{
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_TRUE(manager->mission_start_pending_);
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_TRUE(manager->mission_stop_pending_);
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, MissionCommandsAreRejectedInInvalidStates)
{
  EXPECT_FALSE(manager->stop_mission());
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::STARTING);
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_TRUE(manager->stop_mission());
  spin_nodes();

  manager->transition_to(go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_FALSE(manager->return_home());
  EXPECT_FALSE(manager->self_identify());
}

TEST_F(StateManagerTest, RejectsUnregisteredBehavior)
{
  EXPECT_FALSE(manager->start_mission("unknown_behavior"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, RejectsRegisteredBehaviorWhenServiceIsUnavailable)
{
  EXPECT_FALSE(manager->start_mission("straight_line_test"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, ExplorationCompletionReturnsToIdle)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  auto completion = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  completion->status = go2_msgs::msg::ExplorationStatus::SUCCEEDED;
  manager->exploration_status_callback(completion);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, ExplorationFailureReturnsToIdle)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  auto failure = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  failure->status = go2_msgs::msg::ExplorationStatus::FAILED;
  manager->exploration_status_callback(failure);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, ExplorationFailureReturnsHomeWhenHomeIsKnown)
{
  manager->odom_callback(std::make_shared<nav_msgs::msg::Odometry>());
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  auto failure = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  failure->status = go2_msgs::msg::ExplorationStatus::FAILED;
  manager->exploration_status_callback(failure);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, StartMissionPreservesInitialHomePose)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.frame_id = "map";
  odom->pose.pose.position.x = 1.0;
  odom->pose.pose.position.y = 2.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 1.0);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, 2.0);
  EXPECT_EQ(manager->home_frame_id_, "map");

  // Move robot before starting mission
  odom->pose.pose.position.x = 5.0;
  odom->pose.pose.position.y = 3.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  // Initial home pose (1.0, 2.0) must be preserved forever, NOT overwritten to (5.0, 3.0)
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 1.0);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, 2.0);
  EXPECT_EQ(manager->home_frame_id_, "map");
}

TEST_F(StateManagerTest, StartMissionRejectedWhenBatteryIsLow)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->battery_percent_ = 29.0;
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  auto start_request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto start_response = std::make_shared<go2_msgs::srv::StartMission::Response>();
  start_request->robot_id = manager->robot_id_;
  manager->start_mission_callback(start_request, start_response);

  EXPECT_FALSE(start_response->success);
  EXPECT_EQ(start_response->message, "Batterie trop faible pour lancer une mission");
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

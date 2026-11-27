// Copyright 2026 INF3995-102
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, StartsIdleAndPublishesAtLeastOneState)
{
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  manager->publish_state();

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_TRUE(manager->has_odom_);
  EXPECT_GE(manager->battery_percent_, 0.0);
  EXPECT_LE(manager->battery_percent_, 100.0);
}

TEST_F(StateManagerTest, WaitingForNav2PublishesNotReadyAndRefusesMissions)
{
  manager->wait_for_nav2_ = true;
  go2_msgs::msg::RobotState published;
  auto listener = exploration_node->create_subscription<go2_msgs::msg::RobotState>(
    "state", 10, [&published](const go2_msgs::msg::RobotState & message) {published = message;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager);
  executor.add_node(exploration_node);
  const auto spin = [&executor]() {
      for (int cycle = 0; cycle < 20; ++cycle) {
        executor.spin_some();
        rclcpp::sleep_for(10ms);
      }
    };
  spin();
  manager->publish_state();
  spin();

  EXPECT_EQ(published.state, go2_msgs::msg::RobotState::NOT_READY);
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  manager->nav2_active_ = true;
  manager->publish_state();
  spin();
  EXPECT_EQ(published.state, go2_msgs::msg::RobotState::IDLE);
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
}

// Nav2 is up long before the legs: a mission started then cannot walk.
TEST_F(StateManagerTest, WaitingForTheLegControllerPublishesNotReadyAndRefusesMissions)
{
  manager->wait_for_controller_ = "joint_group_effort_controller";
  manager->publish_state();
  spin_nodes();
  EXPECT_FALSE(manager->ready());
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  manager->controller_active_ = true;
  EXPECT_TRUE(manager->ready());
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
}

TEST_F(StateManagerTest, ServiceCallbacksValidateRobotIdAndSetResponses)
{
  auto start_request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto start_response = std::make_shared<go2_msgs::srv::StartMission::Response>();

  start_request->robot_id = "wrong_robot";
  manager->start_mission_callback(start_request, start_response);
  EXPECT_FALSE(start_response->success);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  start_request->robot_id = manager->robot_id_;
  manager->start_mission_callback(start_request, start_response);
  EXPECT_TRUE(start_response->success);
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);
}

TEST_F(StateManagerTest, NavigationSuccessDoesNotEndExploration)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 7;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);

  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_FALSE(manager->navigation_active_);
  EXPECT_EQ(manager->consecutive_aborts_, 0);
}

TEST_F(StateManagerTest, RepeatedAbortedGoalsDoNotTriggerError)
{
  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  for (uint8_t goal_id = 1; goal_id <= 3; ++goal_id) {
    status->status_list.clear();
    action_msgs::msg::GoalStatus goal_status;
    goal_status.goal_info.goal_id.uuid[0] = goal_id;
    goal_status.status = action_msgs::msg::GoalStatus::STATUS_ABORTED;
    status->status_list.push_back(goal_status);
    manager->nav_status_callback(status);
  }

  EXPECT_EQ(manager->consecutive_aborts_, 3);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  auto duplicate = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus duplicate_status;
  duplicate_status.goal_info.goal_id.uuid[0] = 3;
  duplicate_status.status = action_msgs::msg::GoalStatus::STATUS_ABORTED;
  duplicate->status_list.push_back(duplicate_status);
  manager->nav_status_callback(duplicate);
  EXPECT_EQ(manager->consecutive_aborts_, 3);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

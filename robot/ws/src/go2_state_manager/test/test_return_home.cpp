// Copyright 2026 INF3995-102
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;
using go2_state_manager::GoalHandleNavigateToPose;
using go2_state_manager::NavigateToPose;

TEST_F(StateManagerTest, ReturnHomeStoresPoseAndEntersReturning)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 4.0;
  odom->pose.pose.position.y = -2.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 6.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 4.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, -2.0);
}

TEST_F(StateManagerTest, DirectReturnHomeServiceExposedForRobotId)
{
  ASSERT_NE(manager->direct_return_home_service_, nullptr);
  EXPECT_STREQ(manager->direct_return_home_service_->get_service_name(), "/go2/return_home");
}

TEST_F(StateManagerTest, ReturnHomeStoresInitialPoseAndPreservesIt)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 2.5;
  odom->pose.pose.position.y = -1.5;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->home_tracker_.has_home_pose());
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, -1.5);

  // Subsequent odom updates do not overwrite initial pose
  odom->pose.pose.position.x = 10.0;
  odom->pose.pose.position.y = 8.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, -1.5);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, -1.5);
}

TEST_F(StateManagerTest, ReturnHomeRejectedWithoutInitialPose)
{
  EXPECT_FALSE(manager->home_tracker_.has_home_pose());
  EXPECT_FALSE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, ReturnHomeCancelsActiveExploration)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_EQ(manager->missions_->active_algorithm_, "frontier_exploration");

  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->missions_->active_algorithm_.empty());
}

TEST_F(StateManagerTest, ReturnHomeCompletesWhenReturningWithinOneMeter)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 1.0;
  odom->pose.pose.position.y = 1.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  odom->pose.pose.position.y = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Outside 1m tolerance (dist ~1.28m > 1.0m), should stay RETURNING
  odom->pose.pose.position.x = 2.0;
  odom->pose.pose.position.y = 1.8;
  odom->twist.twist.linear.x = 0.0;
  odom->twist.twist.linear.y = 0.0;
  odom->twist.twist.angular.z = 0.0;
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Move within 1m tolerance and stop (dist ~0.58m <= 1.0m)
  odom->pose.pose.position.x = 1.5;
  odom->pose.pose.position.y = 1.3;
  manager->odom_callback(odom);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeCompletesOnNavStatusSucceeded)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 42;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);
  manager->return_home_->goal_id_ = std::string(
    reinterpret_cast<const char *>(goal_status.goal_info.goal_id.uuid.data()), 16);
  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, NavStatusSucceededIgnoredWhenGoalIdDoesNotMatch)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 42;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);

  // Leftover exploration goal with empty or non-matching RTH goal ID
  manager->return_home_->goal_id_ = "";
  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, StopMissionWhileReturningHaltsAndImmobilizes)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeCallbackValidatesRobotIdAndInitialPose)
{
  auto request = std::make_shared<go2_msgs::srv::ReturnHome::Request>();
  auto response = std::make_shared<go2_msgs::srv::ReturnHome::Response>();

  // Before odom arrives: rejected
  manager->return_home_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Aucune position de départ enregistrée : pas encore d'odométrie");

  // Record initial odom and move away from home
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  // Wrong robot id
  request->robot_id = "wrong_robot";
  manager->return_home_callback(request, response);
  EXPECT_FALSE(response->success);

  // Correct robot id
  request->robot_id = manager->robot_id_;
  manager->return_home_callback(request, response);
  EXPECT_TRUE(response->success);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, ReturnHomeAbortsToErrorOnNavigationFailureWhenFarFromHome)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Robot is at (10.0, 10.0), far from home (dist ~14.1m > 1.0m tolerance)
  odom->pose.pose.position.x = 10.0;
  odom->pose.pose.position.y = 10.0;
  manager->odom_callback(odom);

  GoalHandleNavigateToPose::WrappedResult failed_result;
  failed_result.code = rclcpp_action::ResultCode::ABORTED;
  failed_result.result = std::make_shared<NavigateToPose::Result>();
  // Each abort sends the goal again, up to nav_abort_limit.
  for (int i = 0; i < manager->return_home_->config_.abort_limit; ++i) {
    manager->return_home_->result_callback(failed_result);
    EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  }
  manager->return_home_->result_callback(failed_result);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeSucceedsIfCloseToHomeEvenOnNavAbort)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Robot is within home tolerance (0.25m <= 1.0m)
  odom->pose.pose.position.x = 0.2;
  odom->pose.pose.position.y = 0.15;
  manager->odom_callback(odom);

  GoalHandleNavigateToPose::WrappedResult aborted_result;
  aborted_result.code = rclcpp_action::ResultCode::ABORTED;
  aborted_result.result = std::make_shared<NavigateToPose::Result>();
  manager->return_home_->result_callback(aborted_result);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeRetriesOnNavGoalRejectionAndEntersErrorWhenExhausted)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Max retries = 2
  manager->return_home_->config_.max_retries = 2;

  // Rejection 1
  manager->return_home_->goal_response_callback(nullptr);
  EXPECT_EQ(manager->return_home_->retry_count_, 1);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Rejection 2
  manager->return_home_->goal_response_callback(nullptr);
  EXPECT_EQ(manager->return_home_->retry_count_, 2);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Rejection 3 (exhausted)
  manager->return_home_->goal_response_callback(nullptr);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
}

TEST_F(StateManagerTest, UnavailablePoseLeavesHomeUnchangedAndReturnsEmptyDistance)
{
  manager->home_tracker_.set_configured_home(true, 5.0, 3.0);
  manager->home_tracker_.set_home_position(1.0, 2.0);

  EXPECT_FALSE(manager->return_home_->current_pose().has_value());
  EXPECT_FALSE(manager->return_home_->distance().has_value());
  EXPECT_FALSE(manager->return_home_->arrived());
  EXPECT_FALSE(manager->return_home_->away());

  manager->return_home_->record_current_pose("test");

  EXPECT_FALSE(manager->home_tracker_.has_home_pose());
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 1.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 2.0);
}

TEST_F(StateManagerTest, ReturnHomeDoesNotCompleteOnMissingPoseWhenGoalAborts)
{
  manager->home_tracker_.set_home_position(0.0, 0.0);
  manager->home_tracker_.set_has_home_pose(true);
  ASSERT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  manager->publish_state();

  GoalHandleNavigateToPose::WrappedResult aborted_result;
  aborted_result.code = rclcpp_action::ResultCode::ABORTED;
  aborted_result.result = std::make_shared<NavigateToPose::Result>();
  for (int i = 0; i < manager->return_home_->config_.abort_limit; ++i) {
    manager->return_home_->result_callback(aborted_result);
    EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  }
  manager->return_home_->result_callback(aborted_result);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_NE(manager->state_machine_.error_reason_.find("distance inconnue"), std::string::npos)
    << manager->state_machine_.error_reason_;
}

TEST_F(StateManagerTest, ReturnHomeCompletesImmediatelyWhenAlreadyWithinTolerance)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  // Robot is 0.7m from home (within default 1.0m tolerance)
  odom->pose.pose.position.x = 0.7;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
  EXPECT_TRUE(manager->missions_->active_algorithm_.empty());
}

TEST_F(StateManagerTest, ReturnHomeCompletesOnGoalRejectionWhenWithinTolerance)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->return_home());
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // Robot moves within home tolerance while returning, then Nav2 rejects the goal
  odom->pose.pose.position.x = 0.7;
  manager->odom_callback(odom);
  manager->return_home_->goal_response_callback(nullptr);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

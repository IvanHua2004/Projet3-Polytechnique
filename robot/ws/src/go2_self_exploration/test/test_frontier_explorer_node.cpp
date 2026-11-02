// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_self_exploration/frontier_explorer_node.hpp"

using go2_msgs::msg::ExplorationStatus;
using go2_msgs::srv::StartExploration;
using go2_msgs::srv::StopExploration;
using go2_self_exploration::FrontierExplorerNode;

class FrontierExplorerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/test_frontier_explorer_node"});
    node = std::make_shared<FrontierExplorerNode>(options);
  }

  void TearDown() override
  {
    node.reset();
  }

  // Nav2 answers the goal last sent, at goal, with code.
  void finishGoal(robot_utils::Point2D goal, rclcpp_action::ResultCode code)
  {
    node->last_goal_position_ = goal;
    FrontierExplorerNode::GoalHandleNavigateToPose::WrappedResult result;
    result.code = code;
    node->resultCallback(result);
  }

  std::size_t bans() const {return node->banned_goals_.size();}
  int failures() const {return node->consecutive_goal_failures_;}

  std::shared_ptr<FrontierExplorerNode> node;
};

TEST_F(FrontierExplorerNodeTest, StartsInactive)
{
  EXPECT_FALSE(node->is_exploration_active());
  EXPECT_FALSE(node->is_exploration_finished());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::IDLE);
}

TEST_F(FrontierExplorerNodeTest, StartsOnlyThroughStartService)
{
  auto request = std::make_shared<StartExploration::Request>();
  auto response = std::make_shared<StartExploration::Response>();

  node->startExploration(request, response);

  EXPECT_TRUE(response->success);
  EXPECT_TRUE(node->is_exploration_active());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::RUNNING);
}

TEST_F(FrontierExplorerNodeTest, RejectsSecondStart)
{
  auto request = std::make_shared<StartExploration::Request>();
  auto first_response = std::make_shared<StartExploration::Response>();
  auto second_response = std::make_shared<StartExploration::Response>();

  node->startExploration(request, first_response);
  node->startExploration(request, second_response);

  EXPECT_TRUE(first_response->success);
  EXPECT_FALSE(second_response->success);
  EXPECT_TRUE(node->is_exploration_active());
}

TEST_F(FrontierExplorerNodeTest, StopReturnsToIdle)
{
  auto start_request = std::make_shared<StartExploration::Request>();
  auto start_response = std::make_shared<StartExploration::Response>();
  node->startExploration(start_request, start_response);

  auto stop_request = std::make_shared<StopExploration::Request>();
  auto stop_response = std::make_shared<StopExploration::Response>();
  node->stopExploration(stop_request, stop_response);

  EXPECT_TRUE(stop_response->success);
  EXPECT_FALSE(node->is_exploration_active());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::CANCELED);
}

TEST_F(FrontierExplorerNodeTest, CanRestartAfterStopping)
{
  auto request = std::make_shared<StartExploration::Request>();
  auto first_response = std::make_shared<StartExploration::Response>();
  node->startExploration(request, first_response);

  auto stop_request = std::make_shared<StopExploration::Request>();
  auto stop_response = std::make_shared<StopExploration::Response>();
  node->stopExploration(stop_request, stop_response);

  auto second_response = std::make_shared<StartExploration::Response>();
  node->startExploration(request, second_response);

  EXPECT_TRUE(second_response->success);
  EXPECT_TRUE(node->is_exploration_active());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::RUNNING);
}

TEST_F(FrontierExplorerNodeTest, RejectsRequestsForAnotherRobot)
{
  auto start_request = std::make_shared<StartExploration::Request>();
  start_request->robot_id = "another_robot";
  auto start_response = std::make_shared<StartExploration::Response>();

  node->startExploration(start_request, start_response);

  EXPECT_FALSE(start_response->success);
  EXPECT_FALSE(node->is_exploration_active());
}

// Nav2 reports success even when the planner's tolerance cut the path short of
// a blocked goal; the frontier is then still there and must not be sent again.
TEST_F(FrontierExplorerNodeTest, SetsAReachedGoalAsideWithoutCountingAFailure)
{
  finishGoal({1.0, 2.0}, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(bans(), 1u);
  EXPECT_EQ(failures(), 0);
  finishGoal({3.0, 4.0}, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(bans(), 2u);
  EXPECT_EQ(failures(), 1);
}

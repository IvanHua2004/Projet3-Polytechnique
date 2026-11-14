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

  void setMap(bool frontier_left)
  {
    auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    map->info.width = 5;
    map->info.height = 4;
    map->info.resolution = 0.05;
    map->data.assign(20, 0);
    if (frontier_left) {
      for (const int cell : {4, 9, 14, 19}) {
        map->data[cell] = -1;
      }
    }
    node->latest_map_ = map;
  }

  void findNoGoal(int times)
  {
    for (int i = 0; i < times; ++i) {
      node->handleNoGoal(robot_utils::Point2D{1.0, 1.0}, {});
    }
  }

  int emptyGoals() const {return node->consecutive_empty_goals_;}
  static constexpr int goalsBeforeDone() {return FrontierExplorerNode::EMPTY_GOALS_BEFORE_DONE;}

  std::size_t bans() const {return node->banned_goals_.size();}
  std::size_t visited() const {return node->visited_goals_.size();}
  void announceDrop(const geometry_msgs::msg::Pose & drop) {node->onDropAnnounced(drop);}
  bool doubtDrops() {return node->doubtUnconfirmedDrops();}
  const std::vector<go2_self_exploration::FrontierExplorer::Drop> & drops() const
  {
    return node->drops_;
  }
  int failures() const {return node->consecutive_goal_failures_;}

  // A goal under way, sent age seconds ago.
  void goalUnderWay(robot_utils::Point2D goal, double age)
  {
    node->goal_active_ = true;
    node->last_goal_position_ = goal;
    node->last_goal_sent_at_ = node->get_clock()->now() - rclcpp::Duration::from_seconds(age);
  }

  void cliffStop(uint8_t cause = go2_msgs::msg::SafetyAlert::CLIFF)
  {
    go2_msgs::msg::SafetyAlert stop;
    stop.cause = cause;
    node->onCliffStop(stop);
  }

  bool givingWay() const {return node->giving_way_;}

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
  EXPECT_EQ(visited(), 1u);
  EXPECT_EQ(bans(), 0u);
  EXPECT_EQ(failures(), 0);
  finishGoal({3.0, 4.0}, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(visited(), 1u);
  EXPECT_EQ(bans(), 1u);
  EXPECT_EQ(failures(), 1);
}

// A drop one robot was stopped at is on the shared map for the other too.
TEST_F(FrontierExplorerNodeTest, LearnsADropAnotherRobotFound)
{
  geometry_msgs::msg::Pose drop;
  drop.position.x = 68.8;
  drop.orientation.w = 1.0;
  announceDrop(drop);
  // Its own announcement comes back on the topic.
  announceDrop(drop);
  ASSERT_EQ(drops().size(), 1u);
  EXPECT_TRUE(go2_self_exploration::FrontierExplorer::isPastDrop({72.0, 0.5}, drops()));
}

// A false drop must not hide what lies behind it for the whole mission.
TEST_F(FrontierExplorerNodeTest, KeepsOnlyADropTheRobotIsStoppedAtTwice)
{
  geometry_msgs::msg::Pose drop;
  drop.position.x = 68.8;
  drop.orientation.w = 1.0;
  announceDrop(drop);
  EXPECT_TRUE(doubtDrops());
  EXPECT_TRUE(drops().empty());
  // Sent back there and stopped again, a few centimetres off.
  drop.position.x = 68.7;
  announceDrop(drop);
  ASSERT_EQ(drops().size(), 1u);
  EXPECT_FALSE(doubtDrops());
  EXPECT_EQ(drops().size(), 1u);
}

// cliff_guard holds the robot short of a drop on the way to the goal.
TEST_F(FrontierExplorerNodeTest, SetsAGoalPastADropAsideAtOnce)
{
  // Just sent: the robot may still be turning away from an edge behind it.
  goalUnderWay({5.0, 1.0}, 0.0);
  cliffStop();
  EXPECT_EQ(bans(), 0u);

  goalUnderWay({5.0, 1.0}, 5.0);
  cliffStop();
  EXPECT_EQ(bans(), 1u);
  EXPECT_TRUE(givingWay());
  // Once is enough: the stops that follow until the cancel lands change nothing.
  cliffStop();
  EXPECT_EQ(bans(), 1u);

  // And the cancel's result counts no failure.
  finishGoal({5.0, 1.0}, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(failures(), 0);
}

TEST_F(FrontierExplorerNodeTest, IgnoresAStopWithNoGoalOrForAnotherCause)
{
  cliffStop();
  EXPECT_EQ(bans(), 0u);
  goalUnderWay({5.0, 1.0}, 5.0);
  cliffStop(go2_msgs::msg::SafetyAlert::SENSOR_SILENT);
  EXPECT_EQ(bans(), 0u);
}

TEST_F(FrontierExplorerNodeTest, WaitsWhenAFrontierIsLeftOnlyForAnotherRobot)
{
  setMap(true);
  findNoGoal(goalsBeforeDone() * 2);
  EXPECT_FALSE(node->is_exploration_finished());
  EXPECT_EQ(emptyGoals(), 0);
}

TEST_F(FrontierExplorerNodeTest, FinishesWhenNoFrontierIsLeftAtAll)
{
  setMap(false);
  findNoGoal(goalsBeforeDone());
  EXPECT_TRUE(node->is_exploration_finished());
}

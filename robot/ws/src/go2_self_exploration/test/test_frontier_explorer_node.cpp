// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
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

  // The state manager's zone; no vertex removes it.
  void setZone(const std::vector<std::pair<float, float>> & vertices)
  {
    geometry_msgs::msg::PolygonStamped zone;
    zone.header.frame_id = "map";
    for (const auto & [x, y] : vertices) {
      geometry_msgs::msg::Point32 point;
      point.x = x;
      point.y = y;
      zone.polygon.points.push_back(point);
    }
    node->onZone(zone);
  }

  // x from -1 to 3, y from -1 to 1.
  void setRectangle() {setZone({{-1.0F, -1.0F}, {3.0F, -1.0F}, {3.0F, 1.0F}, {-1.0F, 1.0F}});}
  bool hasZone() const {return node->zone_.has_value();}

  // The robot's own map, from x = 0 to length and y = -2 to 2: its Nav2 plans on it only.
  void setOwnMap(double length)
  {
    auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    map->header.frame_id = "test_own_map";
    map->info.resolution = 0.1F;
    map->info.width = static_cast<uint32_t>(std::lround(length / 0.1));
    map->info.height = 40;
    map->info.origin.position.y = -2.0;
    map->data.assign(static_cast<size_t>(map->info.width) * map->info.height, 0);
    node->own_map_ = map;
    geometry_msgs::msg::TransformStamped placed;
    placed.header.frame_id = "map";
    placed.child_frame_id = "test_own_map";
    placed.transform.rotation.w = 1.0;
    node->tf_buffer_.setTransform(placed, "test", true);
  }
  bool enterZoneFrom(robot_utils::Point2D robot) {return node->sendZoneEntryGoal(robot);}
  robot_utils::Point2D lastGoal() const {return node->last_goal_position_;}
  static constexpr int maxFailures() {return FrontierExplorerNode::MAX_CONSECUTIVE_GOAL_FAILURES;}
  void otherRobotGoesTo(const std::string & robot_id, robot_utils::Point2D goal)
  {
    node->other_robot_goals_[robot_id] = {goal, node->get_clock()->now()};
  }
  void giveWayIfTaken() {node->giveWayIfGoalTaken();}
  bool stuck(double distance_remaining, double seconds)
  {
    return node->noProgress(
      distance_remaining,
      rclcpp::Time(0, 0, RCL_ROS_TIME) + rclcpp::Duration::from_seconds(seconds));
  }
  void abandoning() {node->abandoning_ = true;}
  void givingWayNow() {node->giving_way_ = true;}
  bool isAbandoning() const {return node->abandoning_;}
  bool goalActive() const {return node->goal_active_;}
  void entryGoal() {node->goal_is_entry_ = true;}

  // Where the explorer looks the robot up, as handleNoGoal's callers place it.
  void placeRobot(robot_utils::Point2D robot)
  {
    geometry_msgs::msg::TransformStamped placed;
    placed.header.frame_id = "map";
    placed.child_frame_id = node->robot_frame_;
    placed.transform.translation.x = robot.x;
    placed.transform.translation.y = robot.y;
    placed.transform.rotation.w = 1.0;
    node->tf_buffer_.setTransform(placed, "test", true);
  }

  static constexpr int checksBeforeExplored()
  {
    return FrontierExplorerNode::EXPLORED_CHECKS_BEFORE_DONE;
  }
  bool checkMapExplored() {return node->stopIfMapExplored();}
  void start()
  {
    node->startExploration(
      std::make_shared<StartExploration::Request>(),
      std::make_shared<StartExploration::Response>());
  }
  void announceCompletion(const std::string & robot_id)
  {
    ExplorationStatus completion;
    completion.robot_id = robot_id;
    completion.status = ExplorationStatus::SUCCEEDED;
    node->onCompletionAnnounced(completion);
  }
  // Nav2's answer to the goal numbered sequence, rejected.
  void rejectGoal(uint64_t sequence) {node->goalResponseCallback(nullptr, sequence);}
  uint64_t goalSequence() const {return node->goal_sequence_;}
  bool completionHasListener() const
  {
    return node->completion_announcer_->get_subscription_count() > 0;
  }
  // The merged map, side cells square, never seen.
  void setUnseenMap(uint32_t side)
  {
    auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    map->info.width = side;
    map->info.height = side;
    map->info.resolution = 0.05F;
    map->data.assign(static_cast<std::size_t>(side) * side, -1);
    node->latest_map_ = map;
  }

  void checkFullyExplored(int times)
  {
    for (int i = 0; i < times; ++i) {
      node->stopIfFullyExplored();
    }
  }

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

// The other robot found the edge first: no walking there to be stopped too.
TEST_F(FrontierExplorerNodeTest, LeavesAGoalPastADropAnotherRobotFound)
{
  geometry_msgs::msg::Pose drop;
  drop.position.x = 68.8;
  drop.orientation.w = 1.0;

  goalUnderWay({40.0, 0.0}, 60.0);
  announceDrop(drop);
  EXPECT_FALSE(givingWay());

  drop.position.y = 3.0;
  goalUnderWay({70.3, -0.3}, 60.0);
  announceDrop(drop);
  EXPECT_TRUE(givingWay());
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

TEST_F(FrontierExplorerNodeTest, DropsAGoalOutsideANewSafetyZone)
{
  goalUnderWay({0.5, 0.0}, 5.0);
  setRectangle();
  EXPECT_FALSE(givingWay());

  goalUnderWay({5.0, 0.0}, 5.0);
  setRectangle();
  EXPECT_TRUE(givingWay());
  // The cancel's result is neither a failure nor a reason to ban the goal.
  finishGoal({5.0, 0.0}, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(failures(), 0);
  EXPECT_EQ(bans(), 0u);
}

TEST_F(FrontierExplorerNodeTest, EntersTheSafetyZoneBeforeAnyFrontier)
{
  setRectangle();
  EXPECT_FALSE(enterZoneFrom({0.5, 0.0}));
  EXPECT_TRUE(enterZoneFrom({5.0, 0.0}));
  const double depth = go2_nav::entry_depth(go2_self_exploration::FrontierExplorer::ROBOT_RADIUS);
  EXPECT_NEAR(lastGoal().x, 3.0 - depth, 1e-6);
  EXPECT_NEAR(lastGoal().y, 0.0, 1e-6);
  // Reaching it explores nothing: no frontier's goal to set aside.
  finishGoal(lastGoal(), rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(visited(), 0u);
}

TEST_F(FrontierExplorerNodeTest, ARemovedZoneLeavesTheRobotFree)
{
  setRectangle();
  setZone({});
  EXPECT_FALSE(hasZone());
  EXPECT_FALSE(enterZoneFrom({5.0, 0.0}));
}

// Nav2 may report success short of an entry it cannot reach: it is not retried forever.
TEST_F(FrontierExplorerNodeTest, GivesUpAnEntryThatNeverGetsIn)
{
  setRectangle();
  for (int attempt = 0; attempt < maxFailures(); ++attempt) {
    ASSERT_TRUE(enterZoneFrom({5.0, 0.0}));
    finishGoal(lastGoal(), rclcpp_action::ResultCode::SUCCEEDED);
  }
  EXPECT_NE(node->get_current_status(), ExplorationStatus::FAILED);
  EXPECT_TRUE(enterZoneFrom({5.0, 0.0}));
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::FAILED);
}

// The other robot mapped the zone: Nav2, on this robot's own map, would fail the entry at once.
TEST_F(FrontierExplorerNodeTest, WalksToTheEdgeOfItsMapTowardAZoneOffIt)
{
  setZone({{27.0F, -1.0F}, {33.0F, -1.0F}, {33.0F, 1.0F}, {27.0F, 1.0F}});
  setOwnMap(20.0);
  // Each step gets it closer: none is a failure.
  for (int step = 0; step <= maxFailures() + 1; ++step) {
    ASSERT_TRUE(enterZoneFrom({5.0 + 0.6 * step, 0.0}));
    EXPECT_NEAR(lastGoal().x, 19.95, 1e-6);
    finishGoal(lastGoal(), rclcpp_action::ResultCode::SUCCEEDED);
  }
  EXPECT_NE(node->get_current_status(), ExplorationStatus::FAILED);
  // Stuck at the edge, getting no closer: that still runs out.
  for (int attempt = 0; attempt < maxFailures(); ++attempt) {
    ASSERT_TRUE(enterZoneFrom({11.6, 0.0}));
    finishGoal(lastGoal(), rclcpp_action::ResultCode::SUCCEEDED);
  }
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::FAILED);
}

// An entry goal claims no frontier: another robot's goal nearby does not cancel it.
TEST_F(FrontierExplorerNodeTest, AnEntryGoalIsNotGivenAway)
{
  setRectangle();
  ASSERT_TRUE(enterZoneFrom({5.0, 0.0}));
  otherRobotGoesTo("go2_0", lastGoal());
  giveWayIfTaken();
  EXPECT_FALSE(givingWay());
}

// Nav2 retried one goal for 17 minutes, the robot wriggling in place.
TEST_F(FrontierExplorerNodeTest, GivesUpAGoalWhosePathStopsShortening)
{
  EXPECT_FALSE(stuck(10.0, 0.0));
  EXPECT_FALSE(stuck(8.0, 60.0));
  EXPECT_FALSE(stuck(7.8, 140.0));
  EXPECT_TRUE(stuck(7.8, 151.0));
}

TEST_F(FrontierExplorerNodeTest, AGoalGivenUpIsAFailure)
{
  goalUnderWay({5.0, 1.0}, 5.0);
  abandoning();
  finishGoal({5.0, 1.0}, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(bans(), 1u);
  EXPECT_EQ(failures(), 1);
}

// A corridor found blocked: the longer route is a new one, not a lack of progress.
TEST_F(FrontierExplorerNodeTest, RestartsTheClockOnALongerRoute)
{
  EXPECT_FALSE(stuck(8.0, 0.0));
  EXPECT_FALSE(stuck(30.0, 80.0));
  EXPECT_FALSE(stuck(25.0, 150.0));
  EXPECT_TRUE(stuck(25.0, 241.0));
}

TEST_F(FrontierExplorerNodeTest, AllowsOnlyAFewRouteChangesPerGoal)
{
  EXPECT_FALSE(stuck(5.0, 0.0));
  EXPECT_FALSE(stuck(9.0, 10.0));
  EXPECT_FALSE(stuck(13.0, 20.0));
  EXPECT_FALSE(stuck(17.0, 30.0));
  EXPECT_TRUE(stuck(21.0, 121.0));
}

TEST_F(FrontierExplorerNodeTest, GivingWayClearsAGoalBeingGivenUp)
{
  goalUnderWay({5.0, 1.0}, 5.0);
  abandoning();
  givingWayNow();
  finishGoal({5.0, 1.0}, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(bans(), 0u);
  EXPECT_FALSE(isAbandoning());
}

TEST_F(FrontierExplorerNodeTest, StopsOnTheWayOnceTheMapIsFullyExplored)
{
  node->startExploration(
    std::make_shared<StartExploration::Request>(), std::make_shared<StartExploration::Response>());
  setMap(false);
  placeRobot({1.0, 1.0});
  goalUnderWay({5.0, 1.0}, 5.0);

  // As many searches as without a goal: a map caught half merged does not end the mission.
  checkFullyExplored(goalsBeforeDone() - 1);
  EXPECT_TRUE(goalActive());
  EXPECT_FALSE(node->is_exploration_finished());

  checkFullyExplored(1);
  EXPECT_FALSE(goalActive());
  EXPECT_TRUE(node->is_exploration_finished());
  EXPECT_FALSE(node->is_exploration_active());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::SUCCEEDED);
}

TEST_F(FrontierExplorerNodeTest, KeepsItsGoalWhileAFrontierIsLeft)
{
  setMap(true);
  placeRobot({1.0, 1.0});
  goalUnderWay({5.0, 1.0}, 5.0);
  checkFullyExplored(goalsBeforeDone() * 2);
  EXPECT_TRUE(goalActive());
  EXPECT_FALSE(node->is_exploration_finished());
  EXPECT_EQ(emptyGoals(), 0);
}

TEST_F(FrontierExplorerNodeTest, KeepsAnEntryGoalOnAFullyExploredMap)
{
  setMap(false);
  placeRobot({1.0, 1.0});
  goalUnderWay({5.0, 1.0}, 5.0);
  entryGoal();
  checkFullyExplored(goalsBeforeDone());
  EXPECT_TRUE(goalActive());
  EXPECT_FALSE(node->is_exploration_finished());
}

TEST_F(FrontierExplorerNodeTest, StopsTheFleetOnceTheMapIsExplored)
{
  auto listener = std::make_shared<rclcpp::Node>("completion_listener");
  std::vector<ExplorationStatus> announced;
  auto subscription = listener->create_subscription<ExplorationStatus>(
    "/exploration_complete", 10,
    [&announced](const ExplorationStatus & completion) {announced.push_back(completion);});
  start();
  setMap(false);
  goalUnderWay({5.0, 1.0}, 5.0);

  for (int check = 1; check < checksBeforeExplored(); ++check) {
    EXPECT_FALSE(checkMapExplored());
  }
  EXPECT_TRUE(goalActive());

  // Nothing is kept for a listener discovered late.
  const auto matched_by = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!completionHasListener() && std::chrono::steady_clock::now() < matched_by) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  EXPECT_TRUE(checkMapExplored());
  EXPECT_FALSE(goalActive());
  EXPECT_TRUE(node->is_exploration_finished());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::SUCCEEDED);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (announced.empty() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(50));
  }
  ASSERT_EQ(announced.size(), 1u);
  EXPECT_EQ(announced.front().robot_id, "go2_1");
}

TEST_F(FrontierExplorerNodeTest, AMapExploredOnlyForAMomentDoesNotStop)
{
  start();
  setMap(false);
  for (int check = 1; check < checksBeforeExplored(); ++check) {
    checkMapExplored();
  }
  // The other robot's SLAM jumps, and the merged map has a large unseen area again.
  setUnseenMap(60);
  EXPECT_FALSE(checkMapExplored());
  setMap(false);
  EXPECT_FALSE(checkMapExplored());
  EXPECT_FALSE(node->is_exploration_finished());
}

TEST_F(FrontierExplorerNodeTest, StopsWhenAnotherRobotFindsTheMapExplored)
{
  start();
  goalUnderWay({5.0, 1.0}, 5.0);
  announceCompletion("go2_2");
  EXPECT_FALSE(goalActive());
  EXPECT_TRUE(node->is_exploration_finished());
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::SUCCEEDED);
}

TEST_F(FrontierExplorerNodeTest, IgnoresItsOwnCompletionAndAnyWhenNotExploring)
{
  announceCompletion("go2_2");
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::IDLE);
  start();
  announceCompletion("go2_1");
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::RUNNING);
}

TEST_F(FrontierExplorerNodeTest, TheAnswerToADroppedGoalChangesNothing)
{
  start();
  goalUnderWay({5.0, 1.0}, 5.0);
  const uint64_t dropped = goalSequence();
  node->stopExploration(
    std::make_shared<StopExploration::Request>(), std::make_shared<StopExploration::Response>());
  rejectGoal(dropped);
  EXPECT_EQ(failures(), 0);
  EXPECT_EQ(node->get_current_status(), ExplorationStatus::CANCELED);
}

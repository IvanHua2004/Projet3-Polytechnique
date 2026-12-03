// Copyright 2026 INF3995-102
#include <memory>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

geometry_msgs::msg::Point waypoint(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

void start_trajectory_without_nav2(
  go2_state_manager::StateManager & manager,
  const std::vector<geometry_msgs::msg::Point> & waypoints)
{
  manager.trajectory_->waypoints_ = waypoints;
  manager.trajectory_->index_ = 0;
  manager.trajectory_->status_ = go2_msgs::msg::TrajectoryStatus::RUNNING;
  manager.state_machine_.transition_to(go2_msgs::msg::RobotState::NAVIGATING);
}

}  // namespace

TEST_F(StateManagerTest, FollowTrajectoryCallbackRejectsInvalidRequests)
{
  auto request = std::make_shared<go2_msgs::srv::FollowTrajectory::Request>();
  auto response = std::make_shared<go2_msgs::srv::FollowTrajectory::Response>();

  request->robot_id = "other";
  request->waypoints = {waypoint(1.0, 1.0)};
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);

  request->robot_id = "go2";
  request->waypoints.clear();
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "La trajectoire n'a aucun point");

  request->waypoints = {waypoint(std::nan(""), 1.0)};
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);

  request->waypoints = {waypoint(1.0, 1.0)};
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Nav2 n'est pas disponible");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Le robot est occupé");
}

TEST_F(StateManagerTest, DirectFollowTrajectoryServiceExposedForRobotId)
{
  EXPECT_NE(manager->follow_trajectory_service_, nullptr);
  EXPECT_STREQ(manager->follow_trajectory_service_->get_service_name(), "/go2/follow_trajectory");
}

TEST_F(StateManagerTest, TrajectoryAdvancesThroughWaypointsAndCompletes)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->index_, 1u);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::RUNNING);

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::SUCCEEDED);
}

TEST_F(StateManagerTest, AbortedWaypointBlocksTrajectoryOnceRetriesAreSpent)
{
  manager->trajectory_->config_.abort_limit = 0;
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});

  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::BLOCKED);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
  EXPECT_EQ(manager->trajectory_->message_, "Le point 1 est inaccessible");
}

TEST_F(StateManagerTest, AbortedWaypointIsSentAgainAfterADelayNotAtOnce)
{
  manager->trajectory_->config_.abort_limit = 1;
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});
  const uint64_t sequence = manager->trajectory_->goal_sequence_;

  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->trajectory_->goal_sequence_, sequence);
  ASSERT_NE(manager->trajectory_->step_timer_, nullptr);
  EXPECT_FALSE(manager->trajectory_->step_timer_->is_canceled());
  EXPECT_EQ(manager->trajectory_->abort_count_, 1);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::RUNNING);
}

TEST_F(StateManagerTest, StopMissionClearsBlockedTrajectory)
{
  manager->trajectory_->config_.abort_limit = 0;
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});
  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_TRUE(manager->stop_mission());

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::IDLE);
  EXPECT_TRUE(manager->trajectory_->waypoints_.empty());
}

TEST_F(StateManagerTest, StopMissionCancelsTrajectory)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});

  EXPECT_TRUE(manager->stop_mission());

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::CANCELED);
}

TEST_F(StateManagerTest, FallingWhileNavigatingCancelsTrajectory)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});

  manager->state_machine_.transition_to(go2_msgs::msg::RobotState::ERROR, "fell");

  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::CANCELED);
}

TEST_F(StateManagerTest, ADropOnTheWayBlocksTheTrajectory)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});
  manager->trajectory_->index_ = 1;
  go2_msgs::msg::SafetyAlert stop;
  stop.cause = go2_msgs::msg::SafetyAlert::CLIFF;
  stop.distance = 0.9f;

  manager->trajectory_->cliff_stop_callback(stop);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::BLOCKED);
  EXPECT_EQ(
    manager->trajectory_->message_,
    "Vide détecté à 0,90 m devant le robot, en route vers le point 2");
}

TEST_F(StateManagerTest, ADropJustAfterAWaypointWasSentIsLeftToTheTurn)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});
  manager->trajectory_->goal_sent_at_ = manager->get_clock()->now();
  go2_msgs::msg::SafetyAlert stop;
  stop.cause = go2_msgs::msg::SafetyAlert::CLIFF;

  manager->trajectory_->cliff_stop_callback(stop);

  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::RUNNING);
}

TEST_F(StateManagerTest, ADropDoesNotEndWhatIsNotATrajectory)
{
  go2_msgs::msg::SafetyAlert stop;
  stop.cause = go2_msgs::msg::SafetyAlert::CLIFF;
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  const auto state = manager->state_machine_.state_;

  manager->trajectory_->cliff_stop_callback(stop);

  EXPECT_EQ(manager->state_machine_.state_, state);
  EXPECT_EQ(manager->trajectory_->status_, go2_msgs::msg::TrajectoryStatus::IDLE);
}

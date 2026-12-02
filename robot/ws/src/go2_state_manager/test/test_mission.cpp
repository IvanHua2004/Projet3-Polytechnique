// Copyright 2026 INF3995-102
#include <cmath>
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, StartAndStopMissionTransitionStates)
{
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_TRUE(manager->missions_->start_pending_);
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_TRUE(manager->missions_->stop_pending_);
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, MissionCommandsAreRejectedInInvalidStates)
{
  EXPECT_FALSE(manager->stop_mission());
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::STARTING);
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_TRUE(manager->stop_mission());
  spin_nodes();

  manager->state_machine_.transition_to(go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_FALSE(manager->return_home());
  EXPECT_FALSE(manager->identify_->start());
}

TEST_F(StateManagerTest, RejectsUnregisteredBehavior)
{
  EXPECT_FALSE(manager->start_mission("unknown_behavior"));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, RejectsRegisteredBehaviorWhenServiceIsUnavailable)
{
  EXPECT_FALSE(manager->start_mission("straight_line_test"));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, ExplorationCompletionReturnsToIdle)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  auto completion = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  completion->status = go2_msgs::msg::ExplorationStatus::SUCCEEDED;
  manager->exploration_status_callback(completion);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ExplorationFailureReturnsToIdle)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  auto failure = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  failure->status = go2_msgs::msg::ExplorationStatus::FAILED;
  manager->exploration_status_callback(failure);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->base_->navigation_active_);
}

TEST_F(StateManagerTest, ExplorationFailureReturnsHomeWhenHomeIsKnown)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);

  auto failure = std::make_shared<go2_msgs::msg::ExplorationStatus>();
  failure->status = go2_msgs::msg::ExplorationStatus::FAILED;
  manager->exploration_status_callback(failure);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, StartMissionResetsHomePoseToCurrentPosition)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.frame_id = "map";
  odom->pose.pose.position.x = 1.0;
  odom->pose.pose.position.y = 2.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 1.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 2.0);
  EXPECT_EQ(manager->home_tracker_.frame_id(), "map");

  // Move robot before starting mission 1
  odom->pose.pose.position.x = 5.0;
  odom->pose.pose.position.y = 3.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 5.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 3.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);

  // Move robot, stop mission 1: stopped position becomes the new home pose
  odom->pose.pose.position.x = 8.0;
  odom->pose.pose.position.y = 7.0;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->stop_mission());
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 8.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 7.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);

  // Move robot while IDLE, then start mission 2: home pose resets to (10.0, 11.0)
  odom->pose.pose.position.x = 10.0;
  odom->pose.pose.position.y = 11.0;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 10.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 11.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);
}

TEST_F(StateManagerTest, StopMissionMakesStoppedPositionNewHomeAndPreventsReturnToOldOrigin)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.frame_id = "map";
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  odom->pose.pose.position.x = 6.0;
  odom->pose.pose.position.y = 4.0;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->stop_mission());
  spin_nodes();

  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 6.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 4.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);

  // Low battery while still at the new home does not send the robot back to (0, 0).
  manager->battery_monitor_.set_percent(manager->battery_monitor_.low_threshold() - 1.0);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  // Moving away from the new home triggers RTH toward (6.0, 4.0), not (0.0, 0.0).
  odom->pose.pose.position.x = 9.0;
  odom->pose.pose.position.y = 8.0;
  manager->odom_callback(odom);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 6.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 4.0);
}

TEST_F(StateManagerTest, StopManualTrajectoryMakesStoppedPositionNewHome)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.frame_id = "map";
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  geometry_msgs::msg::Point target;
  target.x = 10.0;
  target.y = 0.0;
  manager->trajectory_->waypoints_ = {target};
  manager->trajectory_->index_ = 0;
  manager->trajectory_->status_ = go2_msgs::msg::TrajectoryStatus::RUNNING;
  manager->geofence_policy_.set_entering(false);
  manager->state_machine_.transition_to(go2_msgs::msg::RobotState::NAVIGATING);

  odom->pose.pose.position.x = 4.0;
  odom->pose.pose.position.y = 2.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->stop_mission());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 4.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 2.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);
}

TEST_F(StateManagerTest, StartMissionResetsHomePoseUsingConfiguredHomeOffset)
{
  manager->home_tracker_.set_configured_home(true, 2.5, 1.0);
  manager->home_tracker_.set_frame_id("map");

  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  odom->pose.pose.position.x = 3.0;
  odom->pose.pose.position.y = 4.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 5.5);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 5.0);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);

  odom->pose.pose.position.x = 6.0;
  odom->pose.pose.position.y = 8.0;
  manager->odom_callback(odom);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 5.0);
}

TEST_F(StateManagerTest, StartMissionResetsHomePoseUsingTfWhenAvailable)
{
  manager->home_tracker_.set_frame_id("map");
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "test_state_manager/base_footprint";
  transform.transform.translation.x = 4.2;
  transform.transform.translation.y = -1.3;
  transform.transform.rotation.w = 1.0;
  manager->base_->tf_buffer_->setTransform(transform, "test", true);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 4.2);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, -1.3);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 0.0);

  transform.transform.translation.x = 7.2;
  transform.transform.translation.y = 2.7;
  manager->base_->tf_buffer_->setTransform(transform, "test", true);
  ASSERT_TRUE(manager->return_home_->distance().has_value());
  EXPECT_DOUBLE_EQ(*manager->return_home_->distance(), 5.0);
}

TEST_F(StateManagerTest, RejectedStartMissionPreservesPreviousHomePose)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.frame_id = "map";
  odom->pose.pose.position.x = 1.0;
  odom->pose.pose.position.y = 2.0;
  manager->odom_callback(odom);

  odom->pose.pose.position.x = 5.0;
  odom->pose.pose.position.y = 3.0;
  manager->odom_callback(odom);

  start_service = exploration_node->create_service<go2_msgs::srv::StartExploration>(
    "exploration/start",
    [](const std::shared_ptr<go2_msgs::srv::StartExploration::Request>,
    std::shared_ptr<go2_msgs::srv::StartExploration::Response> response) {
      response->success = false;
      response->message = "Rejected";
    });

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.x, 1.0);
  EXPECT_DOUBLE_EQ(manager->home_tracker_.home_pose().position.y, 2.0);
}

TEST_F(StateManagerTest, StartMissionRejectedWhenBatteryIsLow)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->battery_monitor_.set_percent(29.0);
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  auto start_request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto start_response = std::make_shared<go2_msgs::srv::StartMission::Response>();
  start_request->robot_id = manager->robot_id_;
  manager->start_mission_callback(start_request, start_response);

  EXPECT_FALSE(start_response->success);
  EXPECT_EQ(start_response->message, "Batterie trop faible pour lancer une mission");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, StopMissionRecoversFromNonFallErrorWhenReadyToWalk)
{
  manager->state_machine_.transition_to(
    go2_msgs::msg::RobotState::ERROR, "Nav2 a refusé le retour à la base");
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);

  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  request->robot_id = manager->robot_id_;
  manager->stop_mission_callback(request, response);

  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, "Robot réinitialisé");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_TRUE(manager->state_machine_.error_reason_.empty());
}

TEST_F(StateManagerTest, StopMissionRefusesRecoveryWhenFallenOrNotWalkable)
{
  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  request->robot_id = manager->robot_id_;

  // Fallen robot cannot recover
  auto imu = std::make_shared<sensor_msgs::msg::Imu>();
  imu->orientation.x = std::sin(1.2 / 2.0);
  imu->orientation.w = std::cos(1.2 / 2.0);
  imu->header.stamp = rclcpp::Time(10, 0, RCL_ROS_TIME);
  manager->imu_callback(imu);
  imu->header.stamp = rclcpp::Time(11, 0, RCL_ROS_TIME);
  manager->imu_callback(imu);
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  manager->stop_mission_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Récupération refusée : le robot est tombé");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);

  // Upright, but Nav2 / leg controller not ready
  manager->fall_detector_ = go2_state_manager::FallDetector{};
  manager->readiness_->config_.wait_for_nav2 = true;
  manager->readiness_->nav2_active_ = false;
  manager->stop_mission_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Récupération refusée : le robot ne peut pas marcher");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);

  // Upright and ready, but battery depleted
  manager->readiness_->config_.wait_for_nav2 = false;
  manager->battery_monitor_.set_percent(0.0);
  manager->stop_mission_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Récupération refusée : le robot ne peut pas marcher");
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
}

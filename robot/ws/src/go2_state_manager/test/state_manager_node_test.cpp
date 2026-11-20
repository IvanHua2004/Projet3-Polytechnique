#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "go2_msgs/msg/exploration_status.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/srv/return_home.hpp"
#include "go2_msgs/srv/self_identify.hpp"
#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/start_mission.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_msgs/srv/stop_mission.hpp"
#include "go2_msgs/srv/follow_trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"

#define private public
#define STATE_MANAGER_NODE_NO_MAIN
#include "../src/state_manager_node.cpp"
#undef STATE_MANAGER_NODE_NO_MAIN
#undef private

using namespace std::chrono_literals;

class StateManagerTest : public ::testing::Test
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
    rclcpp::NodeOptions manager_options;
    manager_options.arguments({"--ros-args", "-r", "__ns:=/test_state_manager"});
    manager_options.append_parameter_override("robot_id", "go2");
    manager = std::make_shared<StateManager>(manager_options);

    rclcpp::NodeOptions exp_options;
    exp_options.arguments({"--ros-args", "-r", "__ns:=/test_state_manager"});
    exploration_node = std::make_shared<rclcpp::Node>("mock_exploration", exp_options);
    start_service = exploration_node->create_service<go2_msgs::srv::StartExploration>(
      "exploration/start",
      [](const std::shared_ptr<go2_msgs::srv::StartExploration::Request>,
      std::shared_ptr<go2_msgs::srv::StartExploration::Response> response) {
        response->success = true;
        response->message = "Exploration started";
      });
    stop_service = exploration_node->create_service<go2_msgs::srv::StopExploration>(
      "exploration/stop",
      [](const std::shared_ptr<go2_msgs::srv::StopExploration::Request>,
      std::shared_ptr<go2_msgs::srv::StopExploration::Response> response) {
        response->success = true;
        response->message = "Exploration stopped";
      });
    spin_nodes();
    ASSERT_TRUE(
      manager->behavior_clients_.at("frontier_exploration").start->wait_for_service(5s));
    ASSERT_TRUE(
      manager->behavior_clients_.at("frontier_exploration").stop->wait_for_service(5s));
  }

  void TearDown() override
  {
    start_service.reset();
    stop_service.reset();
    exploration_node.reset();
    manager.reset();
  }

  void spin_nodes()
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(manager);
    executor.add_node(exploration_node);
    for (int cycle = 0; cycle < 100; ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
  }

  std::shared_ptr<StateManager> manager;
  rclcpp::Node::SharedPtr exploration_node;
  rclcpp::Service<go2_msgs::srv::StartExploration>::SharedPtr start_service;
  rclcpp::Service<go2_msgs::srv::StopExploration>::SharedPtr stop_service;
};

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

TEST_F(StateManagerTest, ReturnHomeStoresPoseAndEntersReturning)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 4.0;
  odom->pose.pose.position.y = -2.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 6.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 4.0);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, -2.0);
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
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  // Tilted 69 degrees, but only for an instant: a stumble.
  manager->imu_callback(imu(1.2, 10.1));
  manager->imu_callback(imu(1.2, 10.3));
  manager->imu_callback(imu(0.0, 10.4));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  // Tilted for half a second: fallen.
  manager->imu_callback(imu(1.2, 11.0));
  manager->imu_callback(imu(1.2, 11.6));
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_NE(manager->error_reason_.find("fell over"), std::string::npos) << manager->error_reason_;
  EXPECT_TRUE(manager->fall_reported_);
}

// odom comes from a 2D filter: its orientation says nothing about a fall.
TEST_F(StateManagerTest, OdometryAloneNeverReportsAFall)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.orientation.x = std::sin(1.2 / 2.0);
  odom->pose.pose.orientation.w = std::cos(1.2 / 2.0);
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, SelfIdentificationRestoresPreviousState)
{
  ASSERT_TRUE(manager->self_identify());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDENTIFYING);
  ASSERT_NE(manager->identify_timer_, nullptr);

  manager->identify_started_ = std::chrono::steady_clock::now() - 4s;
  manager->play_identify();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, StopMissionCancelsIdentification)
{
  ASSERT_TRUE(manager->self_identify());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDENTIFYING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, SelfIdentifyServiceCallbackRejectsWhenRunningOrIdentifying)
{
  auto request = std::make_shared<go2_msgs::srv::SelfIdentify::Request>();
  auto response = std::make_shared<go2_msgs::srv::SelfIdentify::Response>();

  ASSERT_TRUE(manager->self_identify());
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Already identifying");

  EXPECT_TRUE(manager->stop_mission());

  request->robot_id = "wrong_robot";
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);

  request->robot_id = "";
  manager->transition_to(go2_msgs::msg::RobotState::ERROR);
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Robot is in error");
}

TEST_F(StateManagerTest, DirectIdentifyServiceExposedForRobotId)
{
  ASSERT_NE(manager->identify_service_, nullptr);
  EXPECT_STREQ(manager->identify_service_->get_service_name(), "/go2/identify");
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

  EXPECT_TRUE(manager->has_initial_pose_);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, -1.5);

  // Subsequent odom updates do not overwrite initial pose
  odom->pose.pose.position.x = 10.0;
  odom->pose.pose.position.y = 8.0;
  manager->odom_callback(odom);

  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, -1.5);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.x, 2.5);
  EXPECT_DOUBLE_EQ(manager->home_pose_.position.y, -1.5);
}

TEST_F(StateManagerTest, ReturnHomeRejectedWithoutInitialPose)
{
  EXPECT_FALSE(manager->has_initial_pose_);
  EXPECT_FALSE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, ReturnHomeCancelsActiveExploration)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_EQ(manager->active_algorithm_, "frontier_exploration");

  EXPECT_TRUE(manager->return_home());
  spin_nodes();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->active_algorithm_.empty());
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
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Outside 1m tolerance (dist ~1.28m > 1.0m), should stay RETURNING
  odom->pose.pose.position.x = 2.0;
  odom->pose.pose.position.y = 1.8;
  odom->twist.twist.linear.x = 0.0;
  odom->twist.twist.linear.y = 0.0;
  odom->twist.twist.angular.z = 0.0;
  manager->odom_callback(odom);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Move within 1m tolerance and stop (dist ~0.58m <= 1.0m)
  odom->pose.pose.position.x = 1.5;
  odom->pose.pose.position.y = 1.3;
  manager->odom_callback(odom);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeCompletesOnNavStatusSucceeded)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 42;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);
  manager->rth_goal_id_ = std::string(
    reinterpret_cast<const char *>(goal_status.goal_info.goal_id.uuid.data()), 16);
  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, NavStatusSucceededIgnoredWhenGoalIdDoesNotMatch)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 42;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);

  // Leftover exploration goal with empty or non-matching RTH goal ID
  manager->rth_goal_id_ = "";
  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, StopMissionWhileReturningHaltsAndImmobilizes)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeCallbackValidatesRobotIdAndInitialPose)
{
  auto request = std::make_shared<go2_msgs::srv::ReturnHome::Request>();
  auto response = std::make_shared<go2_msgs::srv::ReturnHome::Response>();

  // Before odom arrives: rejected
  manager->return_home_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "No initial pose recorded from /odom yet");

  // Record initial odom
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  // Wrong robot id
  request->robot_id = "wrong_robot";
  manager->return_home_callback(request, response);
  EXPECT_FALSE(response->success);

  // Correct robot id
  request->robot_id = manager->robot_id_;
  manager->return_home_callback(request, response);
  EXPECT_TRUE(response->success);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, BatteryDrainsFasterWhenMoving)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  manager->last_update_ = std::chrono::steady_clock::now() - 10s;
  manager->publish_state();
  const double idle_battery = manager->battery_percent_;

  manager->battery_percent_ = 100.0;
  odom->twist.twist.linear.x = manager->moving_speed_threshold_ + 0.1;
  manager->odom_callback(odom);
  manager->last_update_ = std::chrono::steady_clock::now() - 10s;
  manager->publish_state();

  EXPECT_LT(manager->battery_percent_, idle_battery);
}

TEST_F(StateManagerTest, AutomaticRTHTriggeredWhenBatteryHitsThresholdDuringExploration)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  // Above 30%: remains in exploration
  manager->battery_percent_ = 30.5;
  manager->publish_state();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  // Hits 30% (threshold): automatically abandons exploration and triggers RTH
  manager->battery_percent_ = 30.0;
  manager->publish_state();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->active_algorithm_.empty());
}

TEST_F(StateManagerTest, AutomaticRTHNotTriggeredWhenNotExploring)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->battery_percent_ = 25.0;
  manager->publish_state();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, VirtualDischargeCounterIncreases)
{
  EXPECT_DOUBLE_EQ(manager->total_discharged_percent_, 0.0);
  manager->last_update_ = std::chrono::steady_clock::now() - 10s;
  manager->publish_state();
  EXPECT_GT(manager->total_discharged_percent_, 0.0);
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
  EXPECT_EQ(start_response->message, "Battery too low to start mission");
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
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
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Robot is at (10.0, 10.0), far from home (dist ~14.1m > 1.0m tolerance)
  odom->pose.pose.position.x = 10.0;
  odom->pose.pose.position.y = 10.0;
  manager->odom_callback(odom);

  GoalHandleNavigateToPose::WrappedResult failed_result;
  failed_result.code = rclcpp_action::ResultCode::ABORTED;
  failed_result.result = std::make_shared<NavigateToPose::Result>();
  // Each abort sends the goal again, up to nav_abort_limit.
  for (int i = 0; i < manager->abort_limit_; ++i) {
    manager->rth_result_callback(failed_result);
    EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  }
  manager->rth_result_callback(failed_result);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->navigation_active_);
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
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Robot is within home tolerance (0.25m <= 1.0m)
  odom->pose.pose.position.x = 0.2;
  odom->pose.pose.position.y = 0.15;
  manager->odom_callback(odom);

  GoalHandleNavigateToPose::WrappedResult aborted_result;
  aborted_result.code = rclcpp_action::ResultCode::ABORTED;
  aborted_result.result = std::make_shared<NavigateToPose::Result>();
  manager->rth_result_callback(aborted_result);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->navigation_active_);
}

TEST_F(StateManagerTest, ReturnHomeRetriesOnNavGoalRejectionAndEntersErrorWhenExhausted)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Max retries = 2
  manager->max_rth_retries_ = 2;

  // Rejection 1
  manager->rth_goal_response_callback(nullptr);
  EXPECT_EQ(manager->rth_retry_count_, 1);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Rejection 2
  manager->rth_goal_response_callback(nullptr);
  EXPECT_EQ(manager->rth_retry_count_, 2);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  // Rejection 3 (exhausted)
  manager->rth_goal_response_callback(nullptr);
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
  StateManager & manager, const std::vector<geometry_msgs::msg::Point> & waypoints)
{
  manager.trajectory_ = waypoints;
  manager.trajectory_index_ = 0;
  manager.trajectory_status_ = go2_msgs::msg::TrajectoryStatus::RUNNING;
  manager.transition_to(go2_msgs::msg::RobotState::NAVIGATING);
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
  EXPECT_EQ(response->message, "The trajectory has no waypoint");

  request->waypoints = {waypoint(std::nan(""), 1.0)};
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);

  request->waypoints = {waypoint(1.0, 1.0)};
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Nav2 is not available");
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  manager->follow_trajectory_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "The robot is busy");
}

TEST_F(StateManagerTest, DirectFollowTrajectoryServiceExposedForRobotId)
{
  EXPECT_NE(manager->follow_trajectory_service_, nullptr);
  EXPECT_STREQ(manager->follow_trajectory_service_->get_service_name(), "/go2/follow_trajectory");
}

TEST_F(StateManagerTest, TrajectoryAdvancesThroughWaypointsAndCompletes)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});

  manager->trajectory_result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_index_, 1u);
  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::RUNNING);

  manager->trajectory_result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::SUCCEEDED);
}

TEST_F(StateManagerTest, AbortedWaypointBlocksTrajectoryOnceRetriesAreSpent)
{
  manager->trajectory_abort_limit_ = 0;
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0), waypoint(2.0, 0.0)});

  manager->trajectory_result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::BLOCKED);
  EXPECT_EQ(manager->trajectory_index_, 0u);
  EXPECT_EQ(manager->trajectory_message_, "Waypoint 1 cannot be reached");
}

TEST_F(StateManagerTest, StopMissionClearsBlockedTrajectory)
{
  manager->trajectory_abort_limit_ = 0;
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});
  manager->trajectory_result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_TRUE(manager->stop_mission());

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::IDLE);
  EXPECT_TRUE(manager->trajectory_.empty());
}

TEST_F(StateManagerTest, StopMissionCancelsTrajectory)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});

  EXPECT_TRUE(manager->stop_mission());

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::CANCELED);
}

TEST_F(StateManagerTest, FallingWhileNavigatingCancelsTrajectory)
{
  start_trajectory_without_nav2(*manager, {waypoint(1.0, 0.0)});

  manager->transition_to(go2_msgs::msg::RobotState::ERROR, "fell");

  EXPECT_EQ(manager->trajectory_status_, go2_msgs::msg::TrajectoryStatus::CANCELED);
}

// Copyright 2026 INF3995-102
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "go2_state_manager/fallback_service.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, HeartbeatUpdatesTimestampAndPreservesActiveMission)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->fallback_service_->on_heartbeat();
  EXPECT_TRUE(manager->fallback_service_->heartbeat_received_);
  EXPECT_FALSE(manager->fallback_service_->is_ground_station_lost());

  manager->fallback_service_->check_health();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);
}

TEST_F(StateManagerTest, GroundStationLossDuringExplorationTriggersReturnToBaseFallback)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 2.0;
  odom->pose.pose.position.y = 3.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  odom->pose.pose.position.x = 4.0;
  manager->odom_callback(odom);
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, GroundStationLossDuringExplorationTriggersSafeStopWhenConfigured)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->fallback_service_->set_fallback_behavior("safe_stop");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationLossWhileIdleDoesNotTriggerFallback)
{
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);

  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationLossWhileAlreadyReturningContinuesSafely)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();

  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);
  EXPECT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);

  manager->complete_return_home();
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

TEST_F(StateManagerTest, GroundStationLossFallsBackToSafeStopIfReturnHomeNotPossible)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->home_tracker_.set_has_home_pose(false);
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationReconnectionClearsLostFlag)
{
  manager->fallback_service_->ground_station_lost_ = true;
  manager->fallback_service_->fallback_in_progress_ = true;

  manager->fallback_service_->on_heartbeat();

  EXPECT_FALSE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

TEST_F(StateManagerTest, OdometryTimeoutTriggersSafeStopAndTransitionsToError)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->fallback_service_->last_odom_ =
    manager->get_clock()->now() - rclcpp::Duration::from_seconds(5.0);

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());
  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->ready());
}

TEST_F(StateManagerTest, OdometryTimeoutPreventsMissionStart)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->fallback_service_->last_odom_ =
    manager->get_clock()->now() - rclcpp::Duration::from_seconds(5.0);
  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());
  EXPECT_FALSE(manager->ready());

  EXPECT_FALSE(manager->start_mission("frontier_exploration"));

  auto request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StartMission::Response>();
  request->robot_id = manager->robot_id_;
  manager->start_mission_callback(request, response);

  EXPECT_FALSE(response->success);
  EXPECT_EQ(
    response->message,
    "Cannot start mission: communication with robot is lost (odometry timeout)");
}

TEST_F(StateManagerTest, OdometryRestorationRestoresReadyState)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->fallback_service_->last_odom_ =
    manager->get_clock()->now() - rclcpp::Duration::from_seconds(5.0);
  manager->fallback_service_->check_health();
  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());

  manager->odom_callback(odom);
  manager->fallback_service_->check_health();

  EXPECT_FALSE(manager->fallback_service_->is_robot_communication_lost());
  EXPECT_TRUE(manager->ready());
}

TEST_F(StateManagerTest, ReturnToBaseFallbackNav2FailureHaltsRobotInError)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();

  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;
  manager->fallback_service_->check_health();

  ASSERT_EQ(manager->state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());

  manager->abort_return_home("Nav2 failed during fallback");

  EXPECT_EQ(manager->state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

class MockFallbackHandler : public go2_state_manager::IFallbackHandler
{
public:
  bool return_home_result{true};
  bool return_home_called{false};
  std::string return_home_reason;

  bool safe_stop_called{false};
  std::string safe_stop_reason;

  bool error_reported{false};
  std::string error_reason;

  bool has_initial_pose_val{true};
  bool is_ready_val{true};
  uint8_t current_state_val{1};  // 1: EXPLORING

  bool execute_return_home(const std::string & reason) override
  {
    return_home_called = true;
    return_home_reason = reason;
    return return_home_result;
  }

  void execute_safe_stop(const std::string & reason) override
  {
    safe_stop_called = true;
    safe_stop_reason = reason;
  }

  void report_communication_error(const std::string & reason) override
  {
    error_reported = true;
    error_reason = reason;
  }

  bool has_initial_pose() const override {return has_initial_pose_val;}
  bool is_ready() const override {return is_ready_val;}
  uint8_t current_state() const override {return current_state_val;}
};

class FallbackServiceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_fallback_node");
    handler = std::make_unique<MockFallbackHandler>();
    service = std::make_unique<go2_state_manager::FallbackService>(*node, "go2", *handler);
  }

  void TearDown() override
  {
    service.reset();
    handler.reset();
    node.reset();
  }

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<MockFallbackHandler> handler;
  std::unique_ptr<go2_state_manager::FallbackService> service;
};

TEST_F(FallbackServiceTest, HeartbeatRestoresGroundStationConnection)
{
  service->ground_station_lost_ = true;
  service->fallback_in_progress_ = true;

  service->on_heartbeat();

  EXPECT_FALSE(service->is_ground_station_lost());
  EXPECT_FALSE(service->is_fallback_in_progress());
}

TEST_F(FallbackServiceTest, HeartbeatTimeoutTriggersReturnHomeWhenConfigured)
{
  handler->current_state_val = 1;  // EXPLORING
  handler->has_initial_pose_val = true;
  handler->is_ready_val = true;
  service->set_fallback_behavior("return_to_base");
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_TRUE(service->is_ground_station_lost());
  EXPECT_TRUE(service->is_fallback_in_progress());
  EXPECT_TRUE(handler->return_home_called);
  EXPECT_FALSE(handler->safe_stop_called);
}

TEST_F(FallbackServiceTest, HeartbeatTimeoutTriggersSafeStopWhenReturnHomeFails)
{
  handler->current_state_val = 1;  // EXPLORING
  handler->has_initial_pose_val = true;
  handler->is_ready_val = true;
  handler->return_home_result = false;  // Return home rejected
  service->set_fallback_behavior("return_to_base");
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_TRUE(service->is_ground_station_lost());
  EXPECT_TRUE(service->is_fallback_in_progress());
  EXPECT_TRUE(handler->return_home_called);
  EXPECT_TRUE(handler->safe_stop_called);
}

TEST_F(FallbackServiceTest, HeartbeatTimeoutTriggersSafeStopWhenBehaviorIsSafeStop)
{
  handler->current_state_val = 1;  // EXPLORING
  service->set_fallback_behavior("safe_stop");
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_TRUE(service->is_ground_station_lost());
  EXPECT_TRUE(service->is_fallback_in_progress());
  EXPECT_FALSE(handler->return_home_called);
  EXPECT_TRUE(handler->safe_stop_called);
}

TEST_F(FallbackServiceTest, OdometryTimeoutTriggersSafeStopAndErrorReport)
{
  service->record_odometry(node->get_clock()->now());
  service->last_odom_ = node->get_clock()->now() - rclcpp::Duration::from_seconds(5.0);

  service->check_health();

  EXPECT_TRUE(service->is_robot_communication_lost());
  EXPECT_TRUE(handler->safe_stop_called);
  EXPECT_TRUE(handler->error_reported);
}

TEST_F(FallbackServiceTest, OdometryRestorationClearsRobotCommunicationLost)
{
  service->record_odometry(node->get_clock()->now());
  service->last_odom_ = node->get_clock()->now() - rclcpp::Duration::from_seconds(5.0);
  service->check_health();
  EXPECT_TRUE(service->is_robot_communication_lost());

  service->record_odometry(node->get_clock()->now());
  service->check_health();
  EXPECT_FALSE(service->is_robot_communication_lost());
}

TEST_F(FallbackServiceTest, DisabledHeartbeatCheckDoesNotTriggerFallback)
{
  handler->current_state_val = 1;  // EXPLORING
  service->set_enable_heartbeat_check(false);
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_FALSE(service->is_ground_station_lost());
  EXPECT_FALSE(service->is_fallback_in_progress());
  EXPECT_FALSE(handler->return_home_called);
  EXPECT_FALSE(handler->safe_stop_called);
}

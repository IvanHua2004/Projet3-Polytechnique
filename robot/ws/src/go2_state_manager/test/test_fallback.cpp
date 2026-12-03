// Copyright 2026 INF3995-102
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "go2_msgs/msg/robot_state.hpp"
#include "go2_state_manager/fallback_service.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

geometry_msgs::msg::Point make_waypoint(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

// Well past the default 2 s sensor timeout.
constexpr double STALE_SAMPLE_AGE_SECONDS = 5.0;

rclcpp::Time stale_stamp(rclcpp::Node & node)
{
  return node.now() - rclcpp::Duration::from_seconds(STALE_SAMPLE_AGE_SECONDS);
}

}  // namespace

TEST_F(StateManagerTest, HeartbeatUpdatesTimestampAndPreservesActiveMission)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->fallback_service_->on_heartbeat();
  EXPECT_TRUE(manager->fallback_service_->heartbeat_received_);
  EXPECT_FALSE(manager->fallback_service_->is_ground_station_lost());

  manager->fallback_service_->check_health();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
}

TEST_F(StateManagerTest, GroundStationLossDuringExplorationTriggersReturnToBaseFallback)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 2.0;
  odom->pose.pose.position.y = 3.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  odom->pose.pose.position.x = 4.0;
  manager->odom_callback(odom);
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, GroundStationLossDuringExplorationTriggersSafeStopWhenConfigured)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->fallback_service_->set_fallback_behavior("safe_stop");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationLossWhileIdleDoesNotTriggerFallback)
{
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationLossWhileIdleTriggersFallbackOnceTrajectoryStarts)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  manager->fallback_service_->set_fallback_behavior("safe_stop");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();
  ASSERT_TRUE(manager->fallback_service_->is_ground_station_lost());
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  manager->trajectory_->start({make_waypoint(2.0, 0.0), make_waypoint(2.0, 2.0)}, "Patrol");
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::NAVIGATING);

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, AlreadyAtBaseAndSafeStopClearFallbackInProgressForLaterPatrols)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  // Robot is already within 1 m of home, so return_to_base finishes immediately in IDLE.
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;
  manager->fallback_service_->check_health();

  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());

  // Starting a patrol later must still be protected by the fallback watchdog.
  odom->pose.pose.position.x = 5.0;
  manager->odom_callback(odom);
  manager->trajectory_->start({make_waypoint(6.0, 0.0), make_waypoint(6.0, 2.0)}, "Patrol");
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::NAVIGATING);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());

  manager->fallback_service_->check_health();

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());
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
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  manager->return_home_->complete();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

TEST_F(StateManagerTest, GroundStationLossFallsBackToSafeStopIfReturnHomeNotPossible)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  manager->home_tracker_.set_has_home_pose(false);
  manager->fallback_service_->set_fallback_behavior("return_to_base");
  manager->fallback_service_->heartbeat_received_ = true;
  manager->fallback_service_->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  manager->fallback_service_->check_health();

  EXPECT_TRUE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, GroundStationReconnectionClearsLostFlag)
{
  manager->fallback_service_->ground_station_lost_ = true;
  manager->fallback_service_->fallback_in_progress_ = true;

  manager->fallback_service_->on_heartbeat();

  EXPECT_FALSE(manager->fallback_service_->is_ground_station_lost());
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

TEST_F(StateManagerTest, SensorTimeoutTransitionsDirectlyToErrorWithoutPublishingIdle)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  manager->fallback_service_->on_raw_odometry();
  manager->fallback_service_->on_imu();

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  std::vector<uint8_t> published_states;
  auto state_sub = exploration_node->create_subscription<go2_msgs::msg::RobotState>(
    "state", 10,
    [&published_states](const go2_msgs::msg::RobotState & msg) {
      published_states.push_back(msg.state);
    });
  spin_nodes();
  published_states.clear();

  // Filtered EKF odom keeps arriving, while raw odom times out on the node clock.
  manager->odom_callback(odom);
  manager->fallback_service_->last_raw_odom_ = stale_stamp(*manager);
  manager->fallback_service_->last_imu_ = manager->now();

  manager->fallback_service_->check_health();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager);
  executor.add_node(exploration_node);
  for (int cycle = 0; cycle < 10; ++cycle) {
    executor.spin_some();
    rclcpp::sleep_for(10ms);
  }

  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->ready());
  ASSERT_FALSE(published_states.empty());
  EXPECT_EQ(
    std::count(
      published_states.begin(), published_states.end(), go2_msgs::msg::RobotState::IDLE),
    0);
  EXPECT_EQ(published_states.front(), go2_msgs::msg::RobotState::ERROR);
}

TEST_F(StateManagerTest, RawOdometryAndImuTopicsAreMonitoredDirectly)
{
  auto raw_odom_pub = exploration_node->create_publisher<nav_msgs::msg::Odometry>("odom/raw", 10);
  auto imu_pub = exploration_node->create_publisher<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS());
  spin_nodes();

  raw_odom_pub->publish(nav_msgs::msg::Odometry());
  imu_pub->publish(sensor_msgs::msg::Imu());
  spin_nodes();

  EXPECT_TRUE(manager->fallback_service_->has_raw_odom_);
  EXPECT_TRUE(manager->fallback_service_->has_imu_);
}

TEST_F(StateManagerTest, OdometryTimeoutPreventsMissionStart)
{
  manager->fallback_service_->on_raw_odometry();
  manager->fallback_service_->last_raw_odom_ = stale_stamp(*manager);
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
  manager->fallback_service_->on_raw_odometry();
  manager->fallback_service_->on_imu();

  manager->fallback_service_->last_imu_ = stale_stamp(*manager);
  manager->fallback_service_->check_health();
  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());
  EXPECT_FALSE(manager->ready());

  // Raw odom alone does not clear communication loss while IMU is still timed out.
  manager->fallback_service_->on_raw_odometry();
  EXPECT_TRUE(manager->fallback_service_->is_robot_communication_lost());

  // Once IMU also recovers, robot communication is restored.
  manager->fallback_service_->on_imu();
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

  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->fallback_service_->is_fallback_in_progress());

  manager->return_home_->abort("Nav2 failed during fallback");

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::ERROR);
  EXPECT_FALSE(manager->fallback_service_->is_fallback_in_progress());
}

class MockFallbackHandler : public go2_state_manager::IFallbackHandler
{
public:
  bool return_home_result{true};
  bool return_home_already_at_base{false};
  bool return_home_called{false};
  std::string return_home_reason;

  bool safe_stop_called{false};
  std::string safe_stop_reason;

  bool error_reported{false};
  std::string error_reason;

  bool has_initial_pose_val{true};
  bool is_ready_val{true};
  uint8_t current_state_val{go2_msgs::msg::RobotState::EXPLORING};

  bool execute_return_home(const std::string & reason) override
  {
    return_home_called = true;
    return_home_reason = reason;
    if (return_home_result) {
      current_state_val = return_home_already_at_base ?
        go2_msgs::msg::RobotState::IDLE :
        go2_msgs::msg::RobotState::RETURNING;
    }
    return return_home_result;
  }

  void execute_safe_stop(const std::string & reason) override
  {
    safe_stop_called = true;
    safe_stop_reason = reason;
    current_state_val = go2_msgs::msg::RobotState::IDLE;
  }

  void report_communication_error(const std::string & reason) override
  {
    error_reported = true;
    error_reason = reason;
    current_state_val = go2_msgs::msg::RobotState::ERROR;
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
  handler->current_state_val = go2_msgs::msg::RobotState::EXPLORING;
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
  handler->current_state_val = go2_msgs::msg::RobotState::EXPLORING;
  handler->has_initial_pose_val = true;
  handler->is_ready_val = true;
  handler->return_home_result = false;
  service->set_fallback_behavior("return_to_base");
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_TRUE(service->is_ground_station_lost());
  EXPECT_FALSE(service->is_fallback_in_progress());
  EXPECT_TRUE(handler->return_home_called);
  EXPECT_TRUE(handler->safe_stop_called);
}

TEST_F(FallbackServiceTest, HeartbeatTimeoutTriggersSafeStopWhenBehaviorIsSafeStop)
{
  handler->current_state_val = go2_msgs::msg::RobotState::EXPLORING;
  service->set_fallback_behavior("safe_stop");
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_TRUE(service->is_ground_station_lost());
  EXPECT_FALSE(service->is_fallback_in_progress());
  EXPECT_FALSE(handler->return_home_called);
  EXPECT_TRUE(handler->safe_stop_called);
}

TEST_F(FallbackServiceTest, SensorTimeoutReportsErrorDirectlyWithoutSafeStop)
{
  service->on_raw_odometry();
  service->on_imu();
  service->last_raw_odom_ = stale_stamp(*node);

  service->check_health();

  EXPECT_TRUE(service->is_robot_communication_lost());
  EXPECT_FALSE(handler->safe_stop_called);
  EXPECT_TRUE(handler->error_reported);
  EXPECT_EQ(handler->current_state_val, go2_msgs::msg::RobotState::ERROR);
}

TEST_F(FallbackServiceTest, SensorRestorationClearsRobotCommunicationLost)
{
  service->on_raw_odometry();
  service->on_imu();
  service->last_imu_ = stale_stamp(*node);
  service->check_health();
  EXPECT_TRUE(service->is_robot_communication_lost());

  service->on_imu();
  service->check_health();
  EXPECT_FALSE(service->is_robot_communication_lost());
}

TEST_F(FallbackServiceTest, DisabledHeartbeatCheckDoesNotTriggerFallback)
{
  handler->current_state_val = go2_msgs::msg::RobotState::EXPLORING;
  service->set_enable_heartbeat_check(false);
  service->heartbeat_received_ = true;
  service->last_heartbeat_ = std::chrono::steady_clock::now() - 10s;

  service->check_health();

  EXPECT_FALSE(service->is_ground_station_lost());
  EXPECT_FALSE(service->is_fallback_in_progress());
  EXPECT_FALSE(handler->return_home_called);
  EXPECT_FALSE(handler->safe_stop_called);
}

namespace
{

constexpr double SIM_ODOM_TIMEOUT_SECONDS = 0.2;
constexpr double SIM_START_SECONDS = 10.0;
constexpr auto WALL_TIME_PAST_TIMEOUT = 600ms;
constexpr auto CLOCK_WAIT_LIMIT = 2s;
constexpr auto CLOCK_POLL_PERIOD = 10ms;

}  // namespace

// The sensor timeout runs on sim time: Gazebo can freeze for a few seconds under software
// rendering, and that must not read as a lost robot.
class SimTimeFallbackServiceTest : public ::testing::Test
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
    node = std::make_shared<rclcpp::Node>(
      "sim_time_fallback_node",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
    clock_node = std::make_shared<rclcpp::Node>("sim_clock_publisher");
    clock_publisher = clock_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    handler = std::make_unique<MockFallbackHandler>();
    service = std::make_unique<go2_state_manager::FallbackService>(*node, "go2", *handler);
    service->set_odom_timeout(SIM_ODOM_TIMEOUT_SECONDS);
  }

  void TearDown() override
  {
    service.reset();
    handler.reset();
    clock_publisher.reset();
    clock_node.reset();
    node.reset();
  }

  // The node's time source reads /clock on its own thread, so this only waits for it.
  bool advance_sim_time_to(double seconds)
  {
    const auto target = rclcpp::Time(0, 0, RCL_ROS_TIME) + rclcpp::Duration::from_seconds(seconds);
    rosgraph_msgs::msg::Clock message;
    message.clock = target;
    const auto deadline = std::chrono::steady_clock::now() + CLOCK_WAIT_LIMIT;
    while (std::chrono::steady_clock::now() < deadline) {
      clock_publisher->publish(message);
      if (node->now() == target) {
        return true;
      }
      rclcpp::sleep_for(CLOCK_POLL_PERIOD);
    }
    return false;
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::Node::SharedPtr clock_node;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher;
  std::unique_ptr<MockFallbackHandler> handler;
  std::unique_ptr<go2_state_manager::FallbackService> service;
};

TEST_F(SimTimeFallbackServiceTest, FrozenSimulationDoesNotTimeOutTheSensors)
{
  ASSERT_TRUE(advance_sim_time_to(SIM_START_SECONDS));
  service->on_raw_odometry();
  service->on_imu();

  // Wall time runs well past the timeout while the sim clock stands still.
  rclcpp::sleep_for(WALL_TIME_PAST_TIMEOUT);
  service->check_health();

  EXPECT_FALSE(service->is_robot_communication_lost());
  EXPECT_FALSE(handler->error_reported);
}

TEST_F(SimTimeFallbackServiceTest, SilentSensorsTimeOutOnceSimTimeAdvances)
{
  ASSERT_TRUE(advance_sim_time_to(SIM_START_SECONDS));
  service->on_raw_odometry();
  service->on_imu();

  ASSERT_TRUE(advance_sim_time_to(SIM_START_SECONDS + 2 * SIM_ODOM_TIMEOUT_SECONDS));
  service->check_health();

  EXPECT_TRUE(service->is_robot_communication_lost());
  EXPECT_TRUE(handler->error_reported);
}

TEST_F(SimTimeFallbackServiceTest, SamplesBeforeTheFirstClockAreIgnored)
{
  // Stamped zero, they would look ten seconds old as soon as the clock arrives.
  service->on_raw_odometry();
  service->on_imu();
  EXPECT_FALSE(service->has_raw_odom_);
  EXPECT_FALSE(service->has_imu_);

  ASSERT_TRUE(advance_sim_time_to(SIM_START_SECONDS));
  service->check_health();
  EXPECT_FALSE(service->is_robot_communication_lost());
}

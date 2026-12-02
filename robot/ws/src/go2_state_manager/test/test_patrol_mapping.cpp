// Copyright 2026 INF3995-102
#include <chrono>
#include <functional>
#include <memory>

#include "slam_toolbox/srv/pause.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

using go2_msgs::msg::RobotState;
using go2_msgs::msg::TrajectoryStatus;

void walk(go2_state_manager::StateManager & manager, bool patrol)
{
  geometry_msgs::msg::Point first;
  geometry_msgs::msg::Point second;
  second.x = 1.0;
  manager.trajectory_->waypoints_ = {first, second};
  manager.trajectory_->index_ = 0;
  manager.trajectory_->observer_ = patrol ? manager.patrol_.get() : nullptr;
  manager.trajectory_->status_ = TrajectoryStatus::RUNNING;
  manager.state_machine_.transition_to(RobotState::NAVIGATING);
}

}  // namespace

class PatrolMappingTest : public StateManagerTest
{
protected:
  void SetUp() override
  {
    StateManagerTest::SetUp();
    start_slam();
    ASSERT_TRUE(settle());
  }

  void TearDown() override
  {
    stop_slam();
    StateManagerTest::TearDown();
  }

  // As slam_toolbox: its service flips the pause, its parameter says where it is.
  void start_slam(bool paused = false)
  {
    toggles = 0;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/test_state_manager"});
    slam = std::make_shared<rclcpp::Node>("slam_toolbox", options);
    slam->declare_parameter("paused_new_measurements", paused);
    pause_service = slam->create_service<slam_toolbox::srv::Pause>(
      "slam_toolbox/pause_new_measurements",
      [this](const std::shared_ptr<slam_toolbox::srv::Pause::Request>,
      std::shared_ptr<slam_toolbox::srv::Pause::Response> response) {
        ++toggles;
        slam->set_parameter({"paused_new_measurements", !mapping_paused()});
        response->status = true;
      });
  }

  void stop_slam()
  {
    pause_service.reset();
    slam.reset();
  }

  bool mapping_paused()
  {
    return slam->get_parameter("paused_new_measurements").as_bool();
  }

  bool spin_until(const std::function<bool()> & done, std::chrono::milliseconds limit = 10s)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(manager);
    if (slam) {
      executor.add_node(slam);
    }
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
    return done();
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    spin_until([]() {return false;}, duration);
  }

  bool settle()
  {
    return spin_until([this]() {return manager->mapping_->paused_ == manager->patrol_->running();});
  }

  bool slam_forgotten()
  {
    return spin_until([this]() {return !manager->mapping_->paused_;});
  }

  rclcpp::Node::SharedPtr slam;
  rclcpp::Service<slam_toolbox::srv::Pause>::SharedPtr pause_service;
  int toggles{0};
};

TEST_F(PatrolMappingTest, PatrolPausesMappingOnceUntilItIsStopped)
{
  EXPECT_FALSE(mapping_paused());

  walk(*manager, true);
  ASSERT_TRUE(settle());
  EXPECT_TRUE(mapping_paused());
  EXPECT_EQ(toggles, 1);

  manager->stop_mission();
  ASSERT_TRUE(settle());
  EXPECT_FALSE(mapping_paused());
  EXPECT_EQ(toggles, 2);
}

TEST_F(PatrolMappingTest, ThePauseAtACheckpointKeepsMappingPaused)
{
  walk(*manager, true);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(settle());

  EXPECT_NE(manager->patrol_->dwell_timer_, nullptr);
  EXPECT_TRUE(mapping_paused());
}

TEST_F(PatrolMappingTest, MappingResumesHoweverThePatrolEnds)
{
  for (const uint8_t next : {RobotState::RETURNING, RobotState::ERROR, RobotState::IDLE}) {
    walk(*manager, true);
    ASSERT_TRUE(settle());
    ASSERT_TRUE(mapping_paused());

    manager->state_machine_.transition_to(next, "end of the patrol");
    ASSERT_TRUE(settle());
    EXPECT_FALSE(mapping_paused()) << "state " << static_cast<int>(next);
  }
}

TEST_F(PatrolMappingTest, AManualTrajectoryKeepsMapping)
{
  walk(*manager, false);
  spin_for(1100ms);

  EXPECT_FALSE(mapping_paused());
  EXPECT_EQ(toggles, 0);
}

TEST_F(PatrolMappingTest, APatrolStoppedBeforeThePauseTookEffectLeavesMappingOn)
{
  for (const auto & delay : {0ms, 300ms, 550ms}) {
    walk(*manager, true);
    spin_for(delay);
    manager->stop_mission();
    ASSERT_TRUE(settle());
    EXPECT_FALSE(mapping_paused());
  }
}

TEST_F(PatrolMappingTest, MappingLeftPausedByARestartedStateManagerResumes)
{
  stop_slam();
  ASSERT_TRUE(slam_forgotten());
  start_slam(true);
  ASSERT_TRUE(settle());

  EXPECT_FALSE(mapping_paused());
  EXPECT_EQ(toggles, 1);
}

TEST_F(PatrolMappingTest, AlreadyPausedMappingIsNotToggledBack)
{
  stop_slam();
  ASSERT_TRUE(slam_forgotten());
  walk(*manager, true);
  start_slam(true);
  ASSERT_TRUE(settle());

  EXPECT_TRUE(mapping_paused());
  EXPECT_EQ(toggles, 0);
}

TEST_F(PatrolMappingTest, SlamRestartedDuringThePatrolIsPausedAgain)
{
  walk(*manager, true);
  ASSERT_TRUE(settle());
  ASSERT_TRUE(mapping_paused());

  stop_slam();
  ASSERT_TRUE(slam_forgotten());
  start_slam();
  ASSERT_TRUE(settle());

  EXPECT_TRUE(mapping_paused());
}

TEST_F(PatrolMappingTest, AnUnansweredRequestIsForgotten)
{
  manager->mapping_->request_pending_ = true;
  manager->mapping_->request_sent_ =
    std::chrono::steady_clock::now() - go2_state_manager::timing::MAPPING_REQUEST_TIMEOUT - 1s;
  walk(*manager, true);
  ASSERT_TRUE(settle());

  EXPECT_TRUE(mapping_paused());
}

TEST_F(PatrolMappingTest, APatrolRunsWithoutSlam)
{
  stop_slam();
  ASSERT_TRUE(slam_forgotten());
  walk(*manager, true);
  spin_for(1100ms);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::RUNNING);
}

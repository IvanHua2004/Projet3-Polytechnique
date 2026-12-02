// Copyright 2026 INF3995-102
#include <memory>
#include <vector>

#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

using go2_msgs::msg::PatrolSnapshot;
using go2_msgs::msg::RobotState;
using go2_msgs::msg::TrajectoryStatus;

geometry_msgs::msg::Point checkpoint(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

const std::vector<geometry_msgs::msg::Point> TWO_CHECKPOINTS = {
  checkpoint(1.0, 0.0), checkpoint(2.0, 1.0)};

// What start_patrol does once Nav2 has accepted, without a Nav2 to accept.
void start_patrol_without_nav2(go2_state_manager::StateManager & manager)
{
  manager.trajectory_->waypoints_ = TWO_CHECKPOINTS;
  manager.trajectory_->index_ = 0;
  manager.trajectory_->observer_ = manager.patrol_.get();
  manager.patrol_->lap_ = 1;
  manager.trajectory_->status_ = TrajectoryStatus::RUNNING;
  manager.state_machine_.transition_to(RobotState::NAVIGATING);
}

sensor_msgs::msg::Image::SharedPtr frame()
{
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->width = 2;
  image->height = 1;
  image->encoding = "rgb8";
  image->step = 6;
  image->data = {255, 0, 0, 0, 255, 0};
  return image;
}

}  // namespace

class PatrolTest : public StateManagerTest
{
protected:
  void SetUp() override
  {
    StateManagerTest::SetUp();
    listener = std::make_shared<rclcpp::Node>("patrol_listener");
    subscription = listener->create_subscription<PatrolSnapshot>(
      "/go2/patrol_snapshot", 10,
      [this](const PatrolSnapshot::SharedPtr message) {snapshots.push_back(*message);});
  }

  void TearDown() override
  {
    subscription.reset();
    listener.reset();
    StateManagerTest::TearDown();
  }

  void spin_with_listener()
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(manager);
    executor.add_node(listener);
    for (int cycle = 0; cycle < 50; ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
  }

  rclcpp::Node::SharedPtr listener;
  rclcpp::Subscription<PatrolSnapshot>::SharedPtr subscription;
  std::vector<PatrolSnapshot> snapshots;
};

TEST_F(PatrolTest, StartPatrolCallbackRejectsInvalidRequests)
{
  auto request = std::make_shared<go2_msgs::srv::StartPatrol::Request>();
  auto response = std::make_shared<go2_msgs::srv::StartPatrol::Response>();

  request->robot_id = "other";
  request->checkpoints = TWO_CHECKPOINTS;
  manager->start_patrol_callback(request, response);
  EXPECT_FALSE(response->success);

  request->robot_id = "go2";
  request->checkpoints = {checkpoint(1.0, 0.0)};
  manager->start_patrol_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Une patrouille demande au moins 2 points de contrôle");

  request->checkpoints = TWO_CHECKPOINTS;
  manager->start_patrol_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Nav2 n'est pas disponible");
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_FALSE(manager->patrol_->active());
}

TEST_F(PatrolTest, PatrolInterfacesAreUnderTheRobotId)
{
  ASSERT_NE(manager->start_patrol_service_, nullptr);
  EXPECT_STREQ(manager->start_patrol_service_->get_service_name(), "/go2/start_patrol");
  EXPECT_STREQ(manager->patrol_->snapshot_publisher_->get_topic_name(), "/go2/patrol_snapshot");
}

TEST_F(PatrolTest, DwellIsNeverShorterThanTwoSeconds)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/test_patrol_dwell"});
  options.append_parameter_override("patrol_dwell_seconds", 0.5);
  const auto hurried = std::make_shared<go2_state_manager::StateManager>(options);

  EXPECT_DOUBLE_EQ(
    hurried->patrol_->config_.dwell_seconds, go2_state_manager::MIN_PATROL_DWELL_SECONDS);
}

TEST_F(PatrolTest, RobotPausesAtACheckpointAndListensToTheCamera)
{
  start_patrol_without_nav2(*manager);

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
  EXPECT_NE(manager->patrol_->dwell_timer_, nullptr);
  EXPECT_NE(manager->patrol_->camera_subscription_, nullptr);
  EXPECT_EQ(manager->trajectory_->message_, "Pause au point de contrôle 1 du tour 1");
}

TEST_F(PatrolTest, SnapshotCarriesTheLastFrameAndItsCheckpoint)
{
  start_patrol_without_nav2(*manager);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  manager->patrol_->camera_callback(frame());

  manager->patrol_->finish_dwell();
  spin_with_listener();

  ASSERT_EQ(snapshots.size(), 1u);
  EXPECT_EQ(snapshots[0].robot_id, "go2");
  EXPECT_EQ(snapshots[0].checkpoint, 0u);
  EXPECT_EQ(snapshots[0].checkpoint_count, 2u);
  EXPECT_EQ(snapshots[0].lap, 1u);
  EXPECT_DOUBLE_EQ(snapshots[0].position.x, 1.0);
  EXPECT_TRUE(snapshots[0].has_image);
  EXPECT_EQ(snapshots[0].image.data.size(), 6u);
  EXPECT_EQ(manager->patrol_->dwell_timer_, nullptr);
  EXPECT_EQ(manager->patrol_->camera_subscription_, nullptr);
  EXPECT_EQ(manager->trajectory_->index_, 1u);
  EXPECT_EQ(manager->trajectory_->message_, "En route vers le point de contrôle 2 du tour 1");
}

TEST_F(PatrolTest, PatrolStartsOverAfterTheLastCheckpoint)
{
  start_patrol_without_nav2(*manager);
  for (int stop = 0; stop < 2; ++stop) {
    manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
    manager->patrol_->finish_dwell();
  }

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::RUNNING);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
  EXPECT_EQ(manager->patrol_->lap_, 2u);
}

TEST_F(PatrolTest, DwellTimerMovesOnWithoutACamera)
{
  start_patrol_without_nav2(*manager);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  // Replaces the timer the arrival started with a short one, so the test
  // does not wait the whole pause.
  manager->patrol_->dwell_timer_ = rclcpp::create_timer(
    manager.get(), manager->get_clock(), rclcpp::Duration::from_seconds(0.05),
    [this]() {manager->patrol_->finish_dwell();});

  spin_with_listener();

  ASSERT_EQ(snapshots.size(), 1u);
  EXPECT_FALSE(snapshots[0].has_image);
  EXPECT_EQ(manager->trajectory_->index_, 1u);
}

TEST_F(PatrolTest, UnreachableCheckpointIsSkipped)
{
  manager->trajectory_->config_.abort_limit = 0;
  start_patrol_without_nav2(*manager);

  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::RUNNING);
  EXPECT_EQ(manager->trajectory_->index_, 1u);
}

TEST_F(PatrolTest, AStepTowardACheckpointOffTheMapIsNotItsArrival)
{
  start_patrol_without_nav2(*manager);
  manager->trajectory_->is_step_ = true;

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
  EXPECT_EQ(manager->patrol_->dwell_timer_, nullptr);
}

TEST_F(PatrolTest, ACheckpointNoStepGetsCloserToIsSkipped)
{
  manager->trajectory_->config_.step_limit = 0;
  start_patrol_without_nav2(*manager);
  manager->trajectory_->is_step_ = true;

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::RUNNING);
  EXPECT_EQ(manager->trajectory_->index_, 1u);
}

TEST_F(PatrolTest, ACheckpointJustPastTheMapsEdgeIsPhotographedBesideIt)
{
  geometry_msgs::msg::TransformStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = manager->now();
  pose.child_frame_id = manager->base_->robot_frame_;
  pose.transform.translation.x = 0.8;
  pose.transform.rotation.w = 1.0;
  manager->base_->tf_buffer_->setTransform(pose, "test", false);
  start_patrol_without_nav2(*manager);
  manager->trajectory_->is_step_ = true;

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_NE(manager->patrol_->dwell_timer_, nullptr);
  EXPECT_EQ(manager->trajectory_->index_, 0u);
}

TEST_F(PatrolTest, PatrolIsBlockedWhenNoCheckpointCanBeReached)
{
  manager->trajectory_->config_.abort_limit = 0;
  start_patrol_without_nav2(*manager);

  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);
  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::BLOCKED);
  EXPECT_EQ(
    manager->trajectory_->message_, "Aucun point de contrôle de la patrouille n'est accessible");
}

TEST_F(PatrolTest, ReachingACheckpointForgetsTheSkippedOnes)
{
  manager->trajectory_->config_.abort_limit = 0;
  start_patrol_without_nav2(*manager);

  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  manager->patrol_->finish_dwell();
  manager->trajectory_->result(rclcpp_action::ResultCode::ABORTED);

  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->patrol_->lap_, 2u);
}

TEST_F(PatrolTest, StopMissionDuringThePauseEndsThePatrol)
{
  start_patrol_without_nav2(*manager);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_TRUE(manager->stop_mission());

  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::CANCELED);
  EXPECT_EQ(manager->trajectory_->message_, "Patrouille arrêtée");
  EXPECT_EQ(manager->patrol_->dwell_timer_, nullptr);
  EXPECT_EQ(manager->patrol_->camera_subscription_, nullptr);
}

TEST_F(PatrolTest, FallingDuringThePauseEndsThePatrol)
{
  start_patrol_without_nav2(*manager);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);

  manager->state_machine_.transition_to(RobotState::ERROR, "fell");

  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::CANCELED);
  EXPECT_EQ(manager->patrol_->dwell_timer_, nullptr);
}

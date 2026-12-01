// Copyright 2026 INF3995-102
#include <chrono>
#include <functional>
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr auto DISCOVERY_TIMEOUT = 10s;
constexpr auto POLL_TIMEOUT = 1s;
constexpr auto SPIN_STEP = 10ms;
constexpr int POLL_ATTEMPTS = 10;

bool spin_until(
  rclcpp::executors::SingleThreadedExecutor & executor,
  const std::function<bool()> & done,
  std::chrono::milliseconds timeout = DISCOVERY_TIMEOUT)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline && !done()) {
    executor.spin_some();
    rclcpp::sleep_for(SPIN_STEP);
  }
  return done();
}

bool poll_nav2(
  rclcpp::executors::SingleThreadedExecutor & executor,
  go2_state_manager::StateManager & waiting, const int & checks)
{
  for (int attempt = 0; attempt < POLL_ATTEMPTS; ++attempt) {
    const int before = checks;
    waiting.readiness_->check_nav2_active();
    const auto answered = [&waiting, &checks, before]() {
        return checks > before && !waiting.readiness_->nav2_check_pending_;
      };
    if (spin_until(executor, answered, POLL_TIMEOUT)) {
      return true;
    }
    waiting.readiness_->nav2_active_client_->prune_pending_requests();
    waiting.readiness_->nav2_check_pending_ = false;
  }
  return false;
}

}  // namespace

TEST_F(StateManagerTest, StartsIdleAndPublishesAtLeastOneState)
{
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  manager->publish_state();

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
  EXPECT_TRUE(manager->base_->has_odom_);
  EXPECT_GE(manager->battery_monitor_.percent(), 0.0);
  EXPECT_LE(manager->battery_monitor_.percent(), 100.0);
}

TEST_F(StateManagerTest, WaitingForNav2PublishesNotReadyAndRefusesMissions)
{
  manager->readiness_->config_.wait_for_nav2 = true;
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
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  manager->readiness_->nav2_active_ = true;
  manager->publish_state();
  spin();
  EXPECT_EQ(published.state, go2_msgs::msg::RobotState::IDLE);
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
}

// Nav2 is up long before the legs: a mission started then cannot walk.
TEST_F(StateManagerTest, WaitingForTheLegControllerPublishesNotReadyAndRefusesMissions)
{
  manager->readiness_->config_.wait_for_controller = "joint_group_effort_controller";
  manager->publish_state();
  spin_nodes();
  EXPECT_FALSE(manager->readiness_->ready());
  EXPECT_FALSE(manager->start_mission("frontier_exploration"));
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  manager->readiness_->controller_active_ = true;
  EXPECT_TRUE(manager->readiness_->ready());
  EXPECT_TRUE(manager->start_mission("frontier_exploration"));
}

// Nav2's action server is up from its configure on, seconds before Nav2 takes goals: a robot
// called ready then had its first goal refused.
TEST_F(StateManagerTest, Nav2IsReadyWhenItsLifecycleManagerSaysSoNotWhenItsActionServerIsUp)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/test_nav2_ready"});
  options.append_parameter_override("robot_id", "go2");
  options.append_parameter_override("wait_for_nav2", true);
  auto waiting = std::make_shared<go2_state_manager::StateManager>(options);
  ASSERT_NE(waiting->readiness_->nav2_timer_, nullptr);
  waiting->readiness_->nav2_timer_->cancel();
  rclcpp::NodeOptions nav2_options;
  nav2_options.arguments({"--ros-args", "-r", "__ns:=/test_nav2_ready"});
  auto nav2 = std::make_shared<rclcpp::Node>("fake_nav2", nav2_options);
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  auto server = rclcpp_action::create_server<NavigateToPose>(
    nav2, "navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::REJECT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(waiting);
  executor.add_node(nav2);
  ASSERT_TRUE(
    spin_until(executor, [&waiting]() {return waiting->nav_client_->action_server_is_ready();}));
  waiting->readiness_->check_nav2_active();
  executor.spin_some();
  EXPECT_FALSE(waiting->readiness_->ready());

  bool active = false;
  int checks = 0;
  using Trigger = std_srvs::srv::Trigger;
  auto is_active = nav2->create_service<Trigger>(
    "lifecycle_manager_navigation/is_active",
    [&active, &checks](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
      ++checks;
      reply->success = active;
    });
  const auto service_up = [&waiting]() {
      return waiting->readiness_->nav2_active_client_->service_is_ready();
    };
  ASSERT_TRUE(spin_until(executor, service_up));
  ASSERT_TRUE(poll_nav2(executor, *waiting, checks));
  EXPECT_FALSE(waiting->readiness_->ready());

  active = true;
  ASSERT_TRUE(poll_nav2(executor, *waiting, checks));
  EXPECT_TRUE(waiting->readiness_->ready());
}

TEST_F(StateManagerTest, WithoutALifecycleManagerTheActionServerDoesOnceTheGraceIsOver)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/test_nav2_grace"});
  options.append_parameter_override("robot_id", "go2");
  options.append_parameter_override("wait_for_nav2", true);
  options.append_parameter_override("nav2_service_grace", 0.0);
  auto waiting = std::make_shared<go2_state_manager::StateManager>(options);
  rclcpp::NodeOptions nav2_options;
  nav2_options.arguments({"--ros-args", "-r", "__ns:=/test_nav2_grace"});
  auto nav2 = std::make_shared<rclcpp::Node>("fake_nav2", nav2_options);
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  auto server = rclcpp_action::create_server<NavigateToPose>(
    nav2, "navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::REJECT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {});
  ASSERT_TRUE(waiting->nav_client_->wait_for_action_server(5s));
  EXPECT_FALSE(waiting->readiness_->ready());

  waiting->readiness_->check_nav2_active();

  EXPECT_TRUE(waiting->readiness_->ready());
}

TEST_F(StateManagerTest, ServiceCallbacksValidateRobotIdAndSetResponses)
{
  auto start_request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto start_response = std::make_shared<go2_msgs::srv::StartMission::Response>();

  start_request->robot_id = "wrong_robot";
  manager->start_mission_callback(start_request, start_response);
  EXPECT_FALSE(start_response->success);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  start_request->robot_id = manager->robot_id_;
  manager->start_mission_callback(start_request, start_response);
  EXPECT_TRUE(start_response->success);
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
}

TEST_F(StateManagerTest, NavigationSuccessDoesNotEndExploration)
{
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  auto status = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus goal_status;
  goal_status.goal_info.goal_id.uuid[0] = 7;
  goal_status.status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
  status->status_list.push_back(goal_status);

  manager->nav_status_callback(status);

  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  EXPECT_FALSE(manager->base_->navigation_active_);
  EXPECT_EQ(manager->consecutive_aborts_, 0);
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
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  auto duplicate = std::make_shared<action_msgs::msg::GoalStatusArray>();
  action_msgs::msg::GoalStatus duplicate_status;
  duplicate_status.goal_info.goal_id.uuid[0] = 3;
  duplicate_status.status = action_msgs::msg::GoalStatus::STATUS_ABORTED;
  duplicate->status_list.push_back(duplicate_status);
  manager->nav_status_callback(duplicate);
  EXPECT_EQ(manager->consecutive_aborts_, 3);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

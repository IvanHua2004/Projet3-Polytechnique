// Copyright 2026 INF3995-102
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;
using ChangeState = lifecycle_msgs::srv::ChangeState;
using GetState = lifecycle_msgs::srv::GetState;
using State = lifecycle_msgs::msg::State;
using Transition = lifecycle_msgs::msg::Transition;

class SlamActivationTest : public ::testing::Test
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

  void start(double delay, std::uint8_t initial_state, const std::string & space)
  {
    state = initial_state;
    const std::vector<std::string> arguments{"--ros-args", "-r", "__ns:=/" + space};
    rclcpp::NodeOptions options;
    options.arguments(arguments);
    options.append_parameter_override("robot_id", "go2");
    options.append_parameter_override("wait_for_nav2", true);
    options.append_parameter_override("slam_stuck_delay", delay);
    manager = std::make_shared<go2_state_manager::StateManager>(options);
    manager->readiness_->nav2_timer_->cancel();
    manager->readiness_->slam_timer_->cancel();

    rclcpp::NodeOptions slam_options;
    slam_options.arguments(arguments);
    slam = std::make_shared<rclcpp::Node>("slam_toolbox", slam_options);
    get_state = slam->create_service<GetState>(
      "slam_toolbox/get_state",
      [this](const GetState::Request::SharedPtr, GetState::Response::SharedPtr response) {
        response->current_state.id = state;
      });
    change_state = slam->create_service<ChangeState>(
      "slam_toolbox/change_state",
      [this](
        const ChangeState::Request::SharedPtr request, ChangeState::Response::SharedPtr response) {
        const auto id = request->transition.id;
        transitions.push_back(id);
        const bool configure =
        id == Transition::TRANSITION_CONFIGURE && state == State::PRIMARY_STATE_UNCONFIGURED;
        const bool activate =
        id == Transition::TRANSITION_ACTIVATE && state == State::PRIMARY_STATE_INACTIVE;
        if (configure) {
          state = State::PRIMARY_STATE_INACTIVE;
        }
        if (activate) {
          state = State::PRIMARY_STATE_ACTIVE;
        }
        response->success = configure || activate;
      });
    executor.add_node(manager);
    executor.add_node(slam);
    ASSERT_TRUE(manager->readiness_->slam_get_state_client_->wait_for_service(5s));
    ASSERT_TRUE(manager->readiness_->slam_change_state_client_->wait_for_service(5s));
  }

  void spin()
  {
    for (int cycle = 0; cycle < 30; ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
  }

  void check()
  {
    manager->readiness_->check_slam_state();
    spin();
  }

  std::shared_ptr<go2_state_manager::StateManager> manager;
  std::shared_ptr<rclcpp::Node> slam;
  rclcpp::Service<GetState>::SharedPtr get_state;
  rclcpp::Service<ChangeState>::SharedPtr change_state;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::uint8_t state{State::PRIMARY_STATE_UNCONFIGURED};
  std::vector<std::uint8_t> transitions;
};

TEST_F(SlamActivationTest, ActivatesSlamLeftInactive)
{
  start(0.0, State::PRIMARY_STATE_INACTIVE, "slam_inactive");
  check();
  EXPECT_TRUE(transitions.empty()) << "the first answer only starts the delay";

  check();

  EXPECT_EQ(transitions, std::vector<std::uint8_t>{Transition::TRANSITION_ACTIVATE});
  EXPECT_EQ(state, State::PRIMARY_STATE_ACTIVE);
}

TEST_F(SlamActivationTest, ConfiguresThenActivatesSlamLeftUnconfigured)
{
  start(0.0, State::PRIMARY_STATE_UNCONFIGURED, "slam_unconfigured");
  for (int cycle = 0; cycle < 6; ++cycle) {
    check();
  }

  EXPECT_EQ(
    transitions, (std::vector<std::uint8_t>{
    Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
  EXPECT_EQ(state, State::PRIMARY_STATE_ACTIVE);
}

TEST_F(SlamActivationTest, LeavesSlamAloneBeforeTheDelayIsOver)
{
  start(60.0, State::PRIMARY_STATE_INACTIVE, "slam_too_early");
  check();
  check();
  check();

  EXPECT_TRUE(transitions.empty());
}

TEST_F(SlamActivationTest, LeavesActiveSlamAloneAndStopsChecking)
{
  start(0.0, State::PRIMARY_STATE_ACTIVE, "slam_active");
  manager->readiness_->slam_timer_->reset();
  check();

  EXPECT_TRUE(transitions.empty());
  EXPECT_TRUE(manager->readiness_->slam_timer_->is_canceled());
}

TEST_F(SlamActivationTest, RestartsTheDelayWhenSlamMovesOn)
{
  start(60.0, State::PRIMARY_STATE_UNCONFIGURED, "slam_moving_on");
  check();
  manager->readiness_->slam_stuck_since_ = std::chrono::steady_clock::now() - 61s;
  state = State::PRIMARY_STATE_INACTIVE;

  check();

  EXPECT_TRUE(transitions.empty()) << "its lifecycle manager is still at work";
}

TEST_F(SlamActivationTest, StopsCheckingOnceNav2IsActive)
{
  start(0.0, State::PRIMARY_STATE_INACTIVE, "slam_nav2_active");
  manager->readiness_->slam_timer_->reset();
  manager->readiness_->nav2_active_ = true;
  check();
  check();

  EXPECT_TRUE(transitions.empty());
  EXPECT_TRUE(manager->readiness_->slam_timer_->is_canceled());
}

TEST_F(SlamActivationTest, ARequestLeftUnansweredDoesNotBlockTheNextCheck)
{
  start(0.0, State::PRIMARY_STATE_INACTIVE, "slam_unanswered");
  executor.remove_node(slam);
  check();
  ASSERT_TRUE(manager->readiness_->slam_request_pending_);
  check();
  EXPECT_TRUE(manager->readiness_->slam_request_pending_);

  manager->readiness_->slam_request_sent_ -= go2_state_manager::timing::SLAM_REQUEST_TIMEOUT + 1s;
  executor.add_node(slam);
  check();
  check();
  check();

  EXPECT_EQ(transitions, std::vector<std::uint8_t>{Transition::TRANSITION_ACTIVATE});
}

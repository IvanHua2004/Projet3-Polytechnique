// Copyright 2026 INF3995-102
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "state_manager_fixture.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;
using Trigger = std_srvs::srv::Trigger;
using lifecycle_msgs::msg::State;

namespace
{

// Answers like Nav2's lifecycle manager, and records the state each managed node was in when it
// was asked to start them up: Jazzy's refuses to configure a node that is not unconfigured.
struct FakeLifecycleManager
{
  FakeLifecycleManager(
    const std::string & name, const std::vector<std::string> & arguments,
    const std::vector<std::string> & node_names)
  {
    rclcpp::NodeOptions options;
    options.arguments(arguments);
    options.append_parameter_override("node_names", node_names);
    node = std::make_shared<rclcpp::Node>(name, options);
    node->declare_parameter<std::vector<std::string>>("node_names", std::vector<std::string>{});
    is_active = node->create_service<Trigger>(
      name + "/is_active",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = active;
      });
    manage_nodes = node->create_service<ManageLifecycleNodes>(
      name + "/manage_nodes",
      [this](
        const ManageLifecycleNodes::Request::SharedPtr request,
        ManageLifecycleNodes::Response::SharedPtr response) {
        commands.push_back(request->command);
        states_at_startup.push_back(managed_states());
        active = startup_works;
        response->success = startup_works;
      });
  }

  std::map<std::string, std::uint8_t> managed_states() const
  {
    std::map<std::string, std::uint8_t> states;
    for (const auto & managed : managed_nodes) {
      states[managed->get_name()] = managed->get_current_state().id();
    }
    return states;
  }

  std::shared_ptr<rclcpp::Node> node;
  rclcpp::Service<Trigger>::SharedPtr is_active;
  rclcpp::Service<ManageLifecycleNodes>::SharedPtr manage_nodes;
  std::vector<std::shared_ptr<rclcpp_lifecycle::LifecycleNode>> managed_nodes;
  bool active{false};
  bool startup_works{true};
  std::vector<int> commands;
  std::vector<std::map<std::string, std::uint8_t>> states_at_startup;
};

}  // namespace

class Nav2RestartTest : public ::testing::Test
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

  void start(
    double delay, int limit, const std::string & space,
    const std::vector<std::string> & nav2_nodes = {})
  {
    arguments = {"--ros-args", "-r", "__ns:=/" + space};
    rclcpp::NodeOptions options;
    options.arguments(arguments);
    options.append_parameter_override("robot_id", "go2");
    options.append_parameter_override("wait_for_nav2", true);
    options.append_parameter_override("nav2_restart_delay", delay);
    options.append_parameter_override("nav2_restart_limit", limit);
    manager = std::make_shared<go2_state_manager::StateManager>(options);
    manager->readiness_->nav2_timer_->cancel();
    manager->readiness_->slam_timer_->cancel();

    nav2 = std::make_unique<FakeLifecycleManager>(
      "lifecycle_manager_navigation", arguments, nav2_nodes);
    executor.add_node(manager);
    executor.add_node(nav2->node);
    ASSERT_TRUE(manager->readiness_->nav2_active_client_->wait_for_service(5s));
    ASSERT_TRUE(manager->readiness_->nav2_restarter_->manage_client_->wait_for_service(5s));
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> managed_node(
    FakeLifecycleManager & lifecycle_manager, const std::string & name, std::uint8_t state)
  {
    rclcpp::NodeOptions options;
    options.arguments(arguments);
    auto managed = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, options);
    if (state != State::PRIMARY_STATE_UNCONFIGURED) {
      managed->configure();
    }
    if (state == State::PRIMARY_STATE_ACTIVE) {
      managed->activate();
    }
    executor.add_node(managed->get_node_base_interface());
    lifecycle_manager.managed_nodes.push_back(managed);
    return managed;
  }

  void spin()
  {
    for (int cycle = 0; cycle < 30; ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
  }

  bool spin_until(const std::function<bool()> & done)
  {
    for (int cycle = 0; cycle < 500 && !done(); ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(10ms);
    }
    return done();
  }

  void check()
  {
    manager->readiness_->check_nav2_active();
    spin();
  }

  std::vector<std::string> arguments;
  std::shared_ptr<go2_state_manager::StateManager> manager;
  std::unique_ptr<FakeLifecycleManager> nav2;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(Nav2RestartTest, StartsNav2AgainWhenItIsStillInactiveAfterTheDelay)
{
  start(0.0, 5, "restart_after_delay");
  check();
  EXPECT_TRUE(nav2->commands.empty()) <<
    "one inactive answer may come before its bringup has begun";

  check();

  EXPECT_EQ(nav2->commands, std::vector<int>{ManageLifecycleNodes::Request::STARTUP});
}

TEST_F(Nav2RestartTest, LeavesNav2AloneBeforeTheDelayIsOver)
{
  start(60.0, 5, "restart_too_early");
  check();
  check();
  check();

  EXPECT_TRUE(nav2->commands.empty());
}

TEST_F(Nav2RestartTest, LeavesNav2AloneWhenItComesUpByItself)
{
  start(0.0, 5, "restart_not_needed");
  check();
  nav2->active = true;

  check();

  EXPECT_TRUE(manager->readiness_->ready());
  EXPECT_TRUE(nav2->commands.empty());
}

TEST_F(Nav2RestartTest, GivesUpAfterTheLimit)
{
  start(0.0, 2, "restart_limit");
  nav2->startup_works = false;
  for (int cycle = 0; cycle < 10; ++cycle) {
    check();
  }

  EXPECT_EQ(nav2->commands.size(), 2u);
  EXPECT_FALSE(manager->readiness_->ready());
}

TEST_F(Nav2RestartTest, ALimitOfZeroNeverRestartsNav2)
{
  start(0.0, 0, "restart_disabled");
  check();
  check();
  check();

  EXPECT_TRUE(nav2->commands.empty());
}

TEST_F(Nav2RestartTest, IsReadyOnceARestartHasBroughtNav2Up)
{
  start(0.0, 5, "restart_works");
  check();
  check();
  check();

  EXPECT_EQ(nav2->commands.size(), 1u);
  EXPECT_TRUE(manager->readiness_->ready());
}

TEST_F(Nav2RestartTest, AStartupLeftUnansweredDoesNotBlockTheNextCheck)
{
  start(0.0, 5, "restart_unanswered");
  check();
  executor.remove_node(nav2->node);
  auto & restarter = *manager->readiness_->nav2_restarter_;
  restarter.on_inactive();
  ASSERT_TRUE(restarter.pending_);
  check();
  EXPECT_TRUE(restarter.pending_);

  restarter.restart_sent_ -= go2_state_manager::timing::NAV2_RESTART_TIMEOUT + 1s;
  check();

  EXPECT_FALSE(restarter.pending_);
}

// An aborted bringup leaves the nodes it reached configured or active. Jazzy's STARTUP then
// fails at once on the first of them, every time.
TEST_F(Nav2RestartTest, ReturnsEveryNodeToUnconfiguredBeforeStartingNav2Again)
{
  start(0.0, 5, "restart_from_unconfigured",
    {"controller_server", "planner_server", "bt_navigator"});
  managed_node(*nav2, "controller_server", State::PRIMARY_STATE_ACTIVE);
  managed_node(*nav2, "planner_server", State::PRIMARY_STATE_INACTIVE);
  managed_node(*nav2, "bt_navigator", State::PRIMARY_STATE_UNCONFIGURED);
  check();
  manager->readiness_->check_nav2_active();

  ASSERT_TRUE(spin_until([this]() {return !nav2->commands.empty();}));

  EXPECT_EQ(nav2->commands, std::vector<int>{ManageLifecycleNodes::Request::STARTUP});
  const std::map<std::string, std::uint8_t> all_unconfigured{
    {"controller_server", State::PRIMARY_STATE_UNCONFIGURED},
    {"planner_server", State::PRIMARY_STATE_UNCONFIGURED},
    {"bt_navigator", State::PRIMARY_STATE_UNCONFIGURED},
  };
  EXPECT_EQ(nav2->states_at_startup.front(), all_unconfigured);
}

// go2_2's SLAM manager timed out asking slam_toolbox its state and gave up: SLAM stayed inactive,
// with no map frame, and its Nav2 could never come up.
TEST_F(Nav2RestartTest, StartsSlamAgainWhenItsBringupAborted)
{
  start(0.0, 5, "restart_slam");
  FakeLifecycleManager slam("lifecycle_manager_slam", arguments, {"slam_toolbox"});
  executor.add_node(slam.node);
  managed_node(slam, "slam_toolbox", State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(
    spin_until(
      [this]() {
        return manager->readiness_->slam_active_client_->service_is_ready();
      }));
  manager->readiness_->check_slam_active();
  spin();
  manager->readiness_->check_slam_active();

  ASSERT_TRUE(spin_until([&slam]() {return !slam.commands.empty();}));

  EXPECT_EQ(slam.commands, std::vector<int>{ManageLifecycleNodes::Request::STARTUP});
  EXPECT_EQ(
    slam.states_at_startup.front(),
    (std::map<std::string, std::uint8_t>{{"slam_toolbox", State::PRIMARY_STATE_UNCONFIGURED}}));
  EXPECT_TRUE(nav2->commands.empty());
}

TEST_F(Nav2RestartTest, SlamIsLeftAloneWithoutItsLifecycleManager)
{
  start(0.0, 5, "restart_no_slam");
  for (int cycle = 0; cycle < 3; ++cycle) {
    manager->readiness_->check_slam_active();
    spin();
  }

  EXPECT_FALSE(manager->readiness_->slam_restarter_->pending_);
  EXPECT_EQ(manager->readiness_->slam_restarter_->restarts_, 0);
}

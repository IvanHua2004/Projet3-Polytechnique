// Copyright 2026 INF3995-102
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "state_manager_fixture.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;
using Trigger = std_srvs::srv::Trigger;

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

  void start(double delay, int limit, const std::string & space)
  {
    const std::vector<std::string> arguments{"--ros-args", "-r", "__ns:=/" + space};
    rclcpp::NodeOptions options;
    options.arguments(arguments);
    options.append_parameter_override("robot_id", "go2");
    options.append_parameter_override("wait_for_nav2", true);
    options.append_parameter_override("nav2_restart_delay", delay);
    options.append_parameter_override("nav2_restart_limit", limit);
    manager = std::make_shared<go2_state_manager::StateManager>(options);
    manager->readiness_->nav2_timer_->cancel();

    rclcpp::NodeOptions nav2_options;
    nav2_options.arguments(arguments);
    nav2 = std::make_shared<rclcpp::Node>("lifecycle_manager_navigation", nav2_options);
    is_active = nav2->create_service<Trigger>(
      "lifecycle_manager_navigation/is_active",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = active;
      });
    manage_nodes = nav2->create_service<ManageLifecycleNodes>(
      "lifecycle_manager_navigation/manage_nodes",
      [this](
        const ManageLifecycleNodes::Request::SharedPtr request,
        ManageLifecycleNodes::Response::SharedPtr response) {
        commands.push_back(request->command);
        active = startup_works;
        response->success = startup_works;
      });
    executor.add_node(manager);
    executor.add_node(nav2);
    ASSERT_TRUE(manager->readiness_->nav2_active_client_->wait_for_service(5s));
    ASSERT_TRUE(manager->readiness_->nav2_manage_client_->wait_for_service(5s));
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
    manager->readiness_->check_nav2_active();
    spin();
  }

  std::shared_ptr<go2_state_manager::StateManager> manager;
  std::shared_ptr<rclcpp::Node> nav2;
  rclcpp::Service<Trigger>::SharedPtr is_active;
  rclcpp::Service<ManageLifecycleNodes>::SharedPtr manage_nodes;
  rclcpp::executors::SingleThreadedExecutor executor;
  bool active{false};
  bool startup_works{true};
  std::vector<int> commands;
};

TEST_F(Nav2RestartTest, StartsNav2AgainWhenItIsStillInactiveAfterTheDelay)
{
  start(0.0, 5, "restart_after_delay");
  check();
  EXPECT_TRUE(commands.empty()) << "one inactive answer may come before its bringup has begun";

  check();

  EXPECT_EQ(commands, std::vector<int>{ManageLifecycleNodes::Request::STARTUP});
}

TEST_F(Nav2RestartTest, LeavesNav2AloneBeforeTheDelayIsOver)
{
  start(60.0, 5, "restart_too_early");
  check();
  check();
  check();

  EXPECT_TRUE(commands.empty());
}

TEST_F(Nav2RestartTest, LeavesNav2AloneWhenItComesUpByItself)
{
  start(0.0, 5, "restart_not_needed");
  check();
  active = true;

  check();

  EXPECT_TRUE(manager->readiness_->ready());
  EXPECT_TRUE(commands.empty());
}

TEST_F(Nav2RestartTest, GivesUpAfterTheLimit)
{
  start(0.0, 2, "restart_limit");
  startup_works = false;
  for (int cycle = 0; cycle < 10; ++cycle) {
    check();
  }

  EXPECT_EQ(commands.size(), 2u);
  EXPECT_FALSE(manager->readiness_->ready());
}

TEST_F(Nav2RestartTest, ALimitOfZeroNeverRestartsNav2)
{
  start(0.0, 0, "restart_disabled");
  check();
  check();
  check();

  EXPECT_TRUE(commands.empty());
}

TEST_F(Nav2RestartTest, IsReadyOnceARestartHasBroughtNav2Up)
{
  start(0.0, 5, "restart_works");
  check();
  check();
  check();

  EXPECT_EQ(commands.size(), 1u);
  EXPECT_TRUE(manager->readiness_->ready());
}

TEST_F(Nav2RestartTest, AStartupLeftUnansweredDoesNotBlockTheNextCheck)
{
  start(0.0, 5, "restart_unanswered");
  check();
  executor.remove_node(nav2);
  manager->readiness_->restart_nav2_if_still_inactive();
  ASSERT_TRUE(manager->readiness_->nav2_restart_pending_);
  check();
  EXPECT_TRUE(manager->readiness_->nav2_restart_pending_);

  manager->readiness_->nav2_restart_sent_ -= go2_state_manager::timing::NAV2_RESTART_TIMEOUT + 1s;
  check();

  EXPECT_FALSE(manager->readiness_->nav2_restart_pending_);
}

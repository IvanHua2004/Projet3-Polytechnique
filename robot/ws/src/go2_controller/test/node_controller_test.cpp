// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <memory>

#include <go2_msgs/msg/robot_state.hpp>
#include <go2_msgs/srv/start_mission.hpp>
#include <go2_msgs/srv/stop_mission.hpp>
#include <rclcpp/rclcpp.hpp>

#define private public
#include "../src/node_controller.cpp"  // NOLINT(build/include)
#undef private

using go2_controller::NodeController;

class NodeControllerTest : public ::testing::Test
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
    rclcpp::NodeOptions controller_options;
    controller_options.arguments({"--ros-args", "-r", "__ns:=/test_node_controller"});
    controller_options.append_parameter_override("robot_id", "go2");
    controller = std::make_shared<NodeController>(controller_options);

    rclcpp::NodeOptions manager_options;
    manager_options.arguments({"--ros-args", "-r", "__ns:=/test_node_controller"});
    manager = std::make_shared<rclcpp::Node>("mock_manager", manager_options);
    start_service = manager->create_service<go2_msgs::srv::StartMission>(
      "mission_manager/start",
      [](const std::shared_ptr<go2_msgs::srv::StartMission::Request>,
      std::shared_ptr<go2_msgs::srv::StartMission::Response> response) {
        response->success = true;
        response->message = "Mission lancée";
      });
    stop_service = manager->create_service<go2_msgs::srv::StopMission>(
      "mission_manager/stop",
      [](const std::shared_ptr<go2_msgs::srv::StopMission::Request>,
      std::shared_ptr<go2_msgs::srv::StopMission::Response> response) {
        response->success = true;
        response->message = "Mission arrêtée";
      });
    spin_nodes();
    ASSERT_TRUE(controller->manager_start_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(controller->manager_stop_client_->wait_for_service(std::chrono::seconds(5)));
  }

  void TearDown() override
  {
    start_service.reset();
    stop_service.reset();
    manager.reset();
    controller.reset();
  }

  void spin_nodes()
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(controller);
    executor.add_node(manager);
    for (int cycle = 0; cycle < 5; ++cycle) {
      executor.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
  }

  std::shared_ptr<NodeController> controller;
  rclcpp::Node::SharedPtr manager;
  rclcpp::Service<go2_msgs::srv::StartMission>::SharedPtr start_service;
  rclcpp::Service<go2_msgs::srv::StopMission>::SharedPtr stop_service;
};

TEST_F(NodeControllerTest, ForwardsAlgorithmSelectionToManager)
{
  auto request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  request->algorithm_id = "unknown";
  auto response = std::make_shared<go2_msgs::srv::StartMission::Response>();

  controller->handle_start_mission(request, response);

  EXPECT_TRUE(response->success);
  EXPECT_TRUE(controller->manager_start_pending_);
}

TEST_F(NodeControllerTest, RejectsAnotherRobot)
{
  auto request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  request->robot_id = "another_robot";
  auto response = std::make_shared<go2_msgs::srv::StartMission::Response>();

  controller->handle_start_mission(request, response);

  EXPECT_FALSE(response->success);
}

TEST_F(NodeControllerTest, RejectsStartWhileNotReady)
{
  controller->manager_state_ = go2_msgs::msg::RobotState::NOT_READY;
  auto request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StartMission::Response>();

  controller->handle_start_mission(request, response);

  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("pas prêt"), std::string::npos) << response->message;
  EXPECT_FALSE(controller->manager_start_pending_);
}

TEST_F(NodeControllerTest, ForwardsStartAndStopToManager)
{
  auto start_request = std::make_shared<go2_msgs::srv::StartMission::Request>();
  auto start_response = std::make_shared<go2_msgs::srv::StartMission::Response>();
  controller->handle_start_mission(start_request, start_response);

  EXPECT_TRUE(start_response->success);
  EXPECT_TRUE(controller->manager_start_pending_);

  controller->relay_manager_state(go2_msgs::msg::RobotState());
  controller->manager_state_ = go2_msgs::msg::RobotState::EXPLORING;
  auto stop_request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto stop_response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  controller->handle_stop_mission(stop_request, stop_response);

  EXPECT_TRUE(stop_response->success);
  EXPECT_TRUE(controller->manager_stop_pending_);
}

TEST_F(NodeControllerTest, RelaysOnlyManagerState)
{
  go2_msgs::msg::RobotState state;
  state.robot_id = "manager_id";
  state.state = go2_msgs::msg::RobotState::EXPLORING;

  controller->relay_manager_state(state);

  EXPECT_EQ(controller->manager_state_, go2_msgs::msg::RobotState::EXPLORING);
}

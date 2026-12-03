// Copyright 2026 INF3995-102
#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

#include "go2_msgs/srv/start_exploration.hpp"
#include "go2_msgs/srv/stop_exploration.hpp"
#include "go2_state_manager/state_manager.hpp"
#include "rclcpp/rclcpp.hpp"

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
    manager = std::make_shared<go2_state_manager::StateManager>(manager_options);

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
    const auto & exploration = manager->missions_->clients_.at("frontier_exploration");
    ASSERT_TRUE(exploration.start->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(exploration.stop->wait_for_service(std::chrono::seconds(5)));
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
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
  }

  std::shared_ptr<go2_state_manager::StateManager> manager;
  rclcpp::Node::SharedPtr exploration_node;
  rclcpp::Service<go2_msgs::srv::StartExploration>::SharedPtr start_service;
  rclcpp::Service<go2_msgs::srv::StopExploration>::SharedPtr stop_service;
};

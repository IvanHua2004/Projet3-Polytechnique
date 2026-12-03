// Copyright 2026 INF3995-102
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, SelfIdentificationRestoresPreviousState)
{
  ASSERT_TRUE(manager->identify_->start());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDENTIFYING);
  ASSERT_NE(manager->identify_->timer_, nullptr);

  manager->identify_->started_ = std::chrono::steady_clock::now() - 4s;
  manager->identify_->play();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, StopMissionCancelsIdentification)
{
  ASSERT_TRUE(manager->identify_->start());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDENTIFYING);

  EXPECT_TRUE(manager->stop_mission());
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, SelfIdentifyServiceCallbackRejectsWhenRunningOrIdentifying)
{
  auto request = std::make_shared<go2_msgs::srv::SelfIdentify::Request>();
  auto response = std::make_shared<go2_msgs::srv::SelfIdentify::Response>();

  ASSERT_TRUE(manager->identify_->start());
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Identification déjà en cours");

  EXPECT_TRUE(manager->stop_mission());

  request->robot_id = "wrong_robot";
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);

  request->robot_id = "";
  manager->state_machine_.transition_to(go2_msgs::msg::RobotState::ERROR);
  manager->self_identify_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Le robot est en erreur");
}

TEST_F(StateManagerTest, DirectIdentifyServiceExposedForRobotId)
{
  ASSERT_NE(manager->identify_service_, nullptr);
  EXPECT_STREQ(manager->identify_service_->get_service_name(), "/go2/identify");
}

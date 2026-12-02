// Copyright 2026 INF3995-102
#include <memory>

#include "action_msgs/msg/goal_status_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

TEST_F(StateManagerTest, BatteryDrainsFasterWhenMoving)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  manager->battery_monitor_.set_last_update(std::chrono::steady_clock::now() - 10s);
  manager->publish_state();
  const double idle_battery = manager->battery_monitor_.percent();

  manager->battery_monitor_.set_percent(100.0);
  odom->twist.twist.linear.x = manager->base_->moving_speed_threshold_ + 0.1;
  manager->odom_callback(odom);
  manager->battery_monitor_.set_last_update(std::chrono::steady_clock::now() - 10s);
  manager->publish_state();

  EXPECT_LT(manager->battery_monitor_.percent(), idle_battery);
}

TEST_F(StateManagerTest, AutomaticRTHTriggeredWhenBatteryHitsThresholdDuringExploration)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  odom->pose.pose.position.y = 0.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  odom->pose.pose.position.x = 5.0;
  manager->odom_callback(odom);

  // Above 30%: remains in exploration
  manager->battery_monitor_.set_percent(30.5);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);

  // Hits 30% (threshold): automatically abandons exploration and triggers RTH
  manager->battery_monitor_.set_percent(30.0);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
  EXPECT_TRUE(manager->missions_->active_algorithm_.empty());
}

TEST_F(StateManagerTest, AutomaticRTHNotTriggeredWhenIdleAtHome)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);

  manager->battery_monitor_.set_percent(25.0);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, AutomaticRTHNotTriggeredWhenIdleWithUnavailablePose)
{
  manager->home_tracker_.set_home_position(0.0, 0.0);
  manager->home_tracker_.set_has_home_pose(true);
  manager->battery_monitor_.set_percent(25.0);

  EXPECT_FALSE(manager->return_home_->away());
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, AutomaticRTHTriggeredOnceWhenIdleAwayFromHome)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);

  manager->battery_monitor_.set_percent(25.0);
  manager->publish_state();
  manager->return_home_on_low_battery();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);

  // The operator stops that walk: the robot stays where it is.
  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  spin_nodes();
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);

  // Above the threshold again (a new battery), the next crossing returns it once more.
  manager->battery_monitor_.set_percent(80.0);
  manager->return_home_on_low_battery();
  EXPECT_FALSE(manager->battery_monitor_.return_sent());
  manager->battery_monitor_.set_percent(25.0);
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, AReturnTheOperatorStartsUnderTheThresholdCountsAsTheBatteryOne)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);
  manager->battery_monitor_.set_percent(25.0);

  ASSERT_TRUE(manager->return_home());
  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  spin_nodes();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, VirtualDischargeCounterIncreases)
{
  EXPECT_DOUBLE_EQ(manager->battery_monitor_.total_discharged(), 0.0);
  manager->battery_monitor_.set_last_update(std::chrono::steady_clock::now() - 10s);
  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_GT(manager->battery_monitor_.total_discharged(), 0.0);
}

TEST_F(StateManagerTest, SetBatteryThresholdUpdatesThresholdAndTriggersRTH)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->pose.pose.position.x = 0.0;
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 2.0;
  manager->odom_callback(odom);

  auto request = std::make_shared<go2_msgs::srv::SetBatteryThreshold::Request>();
  auto response = std::make_shared<go2_msgs::srv::SetBatteryThreshold::Response>();

  // Rejects out-of-range threshold
  request->robot_id = "go2";
  request->threshold = 150.0f;
  manager->set_battery_threshold_callback(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_DOUBLE_EQ(manager->battery_monitor_.low_threshold(), 30.0);

  // Rejects wrong robot_id
  request->robot_id = "other_robot";
  request->threshold = 50.0f;
  manager->set_battery_threshold_callback(request, response);
  EXPECT_FALSE(response->success);

  // Updates threshold and triggers RTH when exploring below new threshold
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  spin_nodes();
  ASSERT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::EXPLORING);
  odom->pose.pose.position.x = 5.0;
  manager->odom_callback(odom);
  manager->battery_monitor_.set_percent(45.0);

  request->robot_id = "go2";
  request->threshold = 50.0f;
  manager->set_battery_threshold_callback(request, response);
  EXPECT_TRUE(response->success);
  EXPECT_DOUBLE_EQ(manager->battery_monitor_.low_threshold(), 50.0);

  manager->publish_state();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::RETURNING);
}

TEST_F(StateManagerTest, AReturnUnderWayWhenTheThresholdIsCrossedCountsAsTheBatteryOne)
{
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  manager->odom_callback(odom);
  odom->pose.pose.position.x = 3.0;
  manager->odom_callback(odom);

  manager->battery_monitor_.set_percent(31.0);
  ASSERT_TRUE(manager->return_home());
  EXPECT_FALSE(manager->battery_monitor_.return_sent());
  manager->battery_monitor_.set_percent(29.0);
  manager->return_home_on_low_battery();
  EXPECT_TRUE(manager->battery_monitor_.return_sent());

  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  spin_nodes();
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

// Copyright 2026 INF3995-102
#include <cmath>
#include <cstdint>
#include <memory>

#include "sensor_msgs/msg/imu.hpp"
#include "state_manager_fixture.hpp"

namespace
{

constexpr double RAMP_RAD = 7.0 * M_PI / 180.0;
constexpr double PERIOD = 0.01;
constexpr double WALK = 0.2;

void climb(go2_state_manager::StateManager & manager, double seconds)
{
  manager.base_->velocity_ = {WALK, 0.0};
  for (double t = PERIOD; t <= seconds; t += PERIOD) {
    auto message = std::make_shared<sensor_msgs::msg::Imu>();
    message->orientation.y = std::sin(-RAMP_RAD / 2.0);
    message->orientation.w = std::cos(-RAMP_RAD / 2.0);
    message->header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
    manager.imu_callback(message);
  }
}

}  // namespace

TEST_F(StateManagerTest, ClimbingTheRampIsSentAsUphill)
{
  climb(*manager, 3.0);

  EXPECT_EQ(manager->slope_detector_.slope(), go2_state_manager::Slope::UP);
  EXPECT_EQ(manager->state_machine_.state_, go2_msgs::msg::RobotState::IDLE);
}

TEST_F(StateManagerTest, TheSlopeThresholdsAreParameters)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/test_slope_parameters"});
  options.append_parameter_override("robot_id", "go2");
  options.append_parameter_override("slope_enter_deg", 10.0);
  auto steep_only = std::make_shared<go2_state_manager::StateManager>(options);

  climb(*steep_only, 3.0);

  EXPECT_EQ(steep_only->slope_detector_.slope(), go2_state_manager::Slope::FLAT);
}

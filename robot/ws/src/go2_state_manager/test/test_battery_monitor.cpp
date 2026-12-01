// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "go2_msgs/msg/robot_state.hpp"
#include "go2_state_manager/battery_monitor.hpp"

using namespace std::chrono_literals;
using go2_msgs::msg::RobotState;
using go2_state_manager::BatteryMonitor;

TEST(BatteryMonitor, DischargesOverElapsedTimeAndMarksDepletedOnce)
{
  const auto t0 = std::chrono::steady_clock::now();
  BatteryMonitor monitor(t0);
  monitor.configure(1.0, false, 0.1, 0.5, 30.0);

  EXPECT_FALSE(monitor.update(t0 + 1s, true, true));
  EXPECT_DOUBLE_EQ(monitor.percent(), 0.5);
  EXPECT_DOUBLE_EQ(monitor.total_discharged(), 0.5);

  EXPECT_TRUE(monitor.update(t0 + 3s, true, true));
  EXPECT_DOUBLE_EQ(monitor.percent(), 0.0);
  EXPECT_TRUE(monitor.try_mark_depleted());
  EXPECT_FALSE(monitor.try_mark_depleted());
}

TEST(BatteryMonitor, ValidatesLowThresholdBounds)
{
  BatteryMonitor monitor;
  EXPECT_FALSE(monitor.set_low_threshold(-1.0));
  EXPECT_FALSE(monitor.set_low_threshold(101.0));
  EXPECT_FALSE(monitor.set_low_threshold(std::nan("")));
  EXPECT_TRUE(monitor.set_low_threshold(45.0));
  EXPECT_DOUBLE_EQ(monitor.low_threshold(), 45.0);
}

TEST(BatteryMonitor, TriggersLowBatteryReturnOnceWhenIdleAwayAndResetsAboveThreshold)
{
  BatteryMonitor monitor;
  monitor.configure(25.0, false, 0.01, 0.02, 30.0);

  // Unknown or at-home pose (away_from_home == false): does not trigger while IDLE.
  EXPECT_FALSE(monitor.should_trigger_return_home(RobotState::IDLE, false, false));

  // Idle away from home: triggers until return starts.
  EXPECT_TRUE(monitor.should_trigger_return_home(RobotState::IDLE, false, true));
  monitor.on_return_home_started();
  EXPECT_TRUE(monitor.return_sent());
  EXPECT_FALSE(monitor.should_trigger_return_home(RobotState::IDLE, false, true));

  // Active mission always triggers when low, even while navigating.
  EXPECT_TRUE(monitor.should_trigger_return_home(RobotState::NAVIGATING, false, false));

  // Recharged above threshold resets return_sent.
  monitor.set_percent(80.0);
  EXPECT_FALSE(monitor.should_trigger_return_home(RobotState::IDLE, false, true));
  EXPECT_FALSE(monitor.return_sent());
}

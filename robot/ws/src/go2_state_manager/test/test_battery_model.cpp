// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include "go2_state_manager/battery_model.hpp"
#include "go2_state_manager/constants.hpp"

using go2_state_manager::BatteryDrain;
using go2_state_manager::clamp_battery_percent;
using go2_state_manager::discharged_percent;
using go2_state_manager::MAX_BATTERY_PERCENT;
using go2_state_manager::MIN_BATTERY_PERCENT;

TEST(ClampBatteryPercent, KeepsTheLevelBetweenEmptyAndFull)
{
  EXPECT_DOUBLE_EQ(clamp_battery_percent(-5.0), MIN_BATTERY_PERCENT);
  EXPECT_DOUBLE_EQ(clamp_battery_percent(42.0), 42.0);
  EXPECT_DOUBLE_EQ(clamp_battery_percent(150.0), MAX_BATTERY_PERCENT);
}

TEST(DischargedPercent, UsesTheMovingRateOnlyWhileMoving)
{
  const BatteryDrain drain{0.01, 0.03};

  EXPECT_DOUBLE_EQ(discharged_percent(drain, false, 10.0), 0.1);
  EXPECT_DOUBLE_EQ(discharged_percent(drain, true, 10.0), 0.3);
  EXPECT_DOUBLE_EQ(discharged_percent(drain, true, 0.0), 0.0);
}

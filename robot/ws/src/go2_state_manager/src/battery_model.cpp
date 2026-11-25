// Copyright 2026 INF3995-102
#include "go2_state_manager/battery_model.hpp"

#include <algorithm>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

double clamp_battery_percent(double percent)
{
  return std::clamp(percent, MIN_BATTERY_PERCENT, MAX_BATTERY_PERCENT);
}

double discharged_percent(const BatteryDrain & drain, bool moving, double elapsed_seconds)
{
  return (moving ? drain.moving_per_second : drain.idle_per_second) * elapsed_seconds;
}

}  // namespace go2_state_manager

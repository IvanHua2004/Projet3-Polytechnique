// Copyright 2026 INF3995-102
#pragma once

namespace go2_state_manager
{

struct BatteryDrain
{
  double idle_per_second;
  double moving_per_second;
};

double clamp_battery_percent(double percent);

double discharged_percent(const BatteryDrain & drain, bool moving, double elapsed_seconds);

}  // namespace go2_state_manager

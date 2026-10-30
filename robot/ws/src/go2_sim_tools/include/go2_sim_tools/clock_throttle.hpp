// Copyright 2026 INF3995-102
//
// Which of Gazebo's clock ticks clock_relay passes on to ROS: the first, then
// the first of each period of simulated time, and any tick that goes back in
// time (a world reset).
#pragma once

#include <cstdint>
#include <optional>

namespace go2_sim_tools
{
class ClockThrottle
{
public:
  explicit ClockThrottle(int64_t period_ns);

  bool pass(int64_t sim_ns);

private:
  int64_t period_ns_;
  std::optional<int64_t> last_ns_;
};
}  // namespace go2_sim_tools

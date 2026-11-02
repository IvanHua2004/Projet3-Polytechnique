// Copyright 2026 INF3995-102
#include "go2_sim_tools/clock_throttle.hpp"

namespace go2_sim_tools
{
ClockThrottle::ClockThrottle(int64_t period_ns)
: period_ns_(period_ns)
{
}

bool ClockThrottle::pass(int64_t sim_ns)
{
  if (last_ns_ && sim_ns >= *last_ns_ && sim_ns / period_ns_ == *last_ns_ / period_ns_) {
    return false;
  }
  last_ns_ = sim_ns;
  return true;
}
}  // namespace go2_sim_tools

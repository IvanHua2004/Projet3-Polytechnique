// Copyright 2026 INF3995-102
#pragma once

#include <limits>

#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{
// The tries toward one goal: they count as failures only while the robot gets no closer.
struct Progress
{
  // The nearest the robot came to the goal (m).
  double best{std::numeric_limits<double>::infinity()};
  int misses{0};

  // Closer by PROGRESS_DISTANCE than at best: best becomes distance and the misses start again.
  bool record(double distance)
  {
    if (distance >= best - PROGRESS_DISTANCE) {
      return false;
    }
    best = distance;
    misses = 0;
    return true;
  }
};
}  // namespace go2_state_manager

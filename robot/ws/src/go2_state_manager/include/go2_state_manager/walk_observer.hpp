// Copyright 2026 INF3995-102
#pragma once

#include <cstddef>
#include <string>

#include "go2_state_manager/ros_types.hpp"

namespace go2_state_manager
{

// Changes what a walk from waypoint to waypoint does at each of them.
class WalkObserver
{
public:
  virtual ~WalkObserver() = default;

  virtual std::string label(std::size_t index) const = 0;
  virtual void reached() = 0;
  // True when the walk goes on without this waypoint.
  virtual bool skip_unreachable(const std::string & message) = 0;
  virtual std::string gave_up_message() const = 0;
  virtual void abandoned() = 0;
  virtual void fill(TrajectoryStatus & status) const = 0;
};

}  // namespace go2_state_manager

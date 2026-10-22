// Copyright 2026 INF3995-102
//
// Create and remove obstacles in a running Gazebo world, through Gazebo's own
// transport rather than ROS: simulation only, like the tools that use it.
#pragma once

#include <string>

#include <gz/transport/Node.hh>

#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
class Spawner
{
public:
  // world is the name inside the .sdf, <world name="...">, not its path.
  explicit Spawner(std::string world);

  // Create a static obstacle with shape's footprint, height tall; report success.
  bool spawn(const Shape & shape, double height);
  // Delete the named model; report success.
  bool remove(const std::string & name);

private:
  gz::transport::Node node_;
  std::string world_;
};
}  // namespace go2_nav

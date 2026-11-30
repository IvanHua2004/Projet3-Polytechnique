// Copyright 2026 INF3995-102
//
// Create and remove obstacles in a running Gazebo world, through Gazebo's own
// transport rather than ROS: simulation only, like the tools that use it.
#pragma once

#include <string>

#include <gz/transport/Node.hh>

#include "go2_sim_tools/avoidance.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace go2_sim_tools
{
class Spawner
{
public:
  explicit Spawner(std::string world);

  bool spawn(const Shape & shape, double height, avoidance::Color color = avoidance::DEFAULT_COLOR);

  // A model from Gazebo's resource path, origin on the floor at the shape's
  // centre. Gazebo accepts any name and only logs a model it cannot find, so
  // the caller checks the model exists first (model_reach).
  bool spawn_model(const Shape & shape, const std::string & model);

  bool remove(const std::string & name);

  // Whether Gazebo answered the last request at all, refusing or not.
  bool answered() const {return answered_;}

private:
  gz::transport::Node node_;
  std::string world_;
  bool answered_{true};
};
}  // namespace go2_sim_tools

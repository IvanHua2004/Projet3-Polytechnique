// Copyright 2026 INF3995-102
#include "go2_sim_tools/spawner.hpp"

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>

#include <cmath>
#include <string>
#include <utility>

#include "go2_sim_tools/avoidance.hpp"

namespace go2_sim_tools
{
namespace
{
constexpr unsigned int GZ_TIMEOUT_MS = 2000;

// At the shape's centre and heading, origin z above the floor.
void set_pose(gz::msgs::EntityFactory & request, const Shape & shape, double z)
{
  request.set_name(shape.name);
  request.set_allow_renaming(false);
  request.mutable_pose()->mutable_position()->set_x(shape.x);
  request.mutable_pose()->mutable_position()->set_y(shape.y);
  request.mutable_pose()->mutable_position()->set_z(z);
  request.mutable_pose()->mutable_orientation()->set_z(std::sin(shape.yaw / 2));
  request.mutable_pose()->mutable_orientation()->set_w(std::cos(shape.yaw / 2));
}
}  // namespace

Spawner::Spawner(std::string world)
: world_(std::move(world))
{
}

bool Spawner::spawn(const Shape & shape, double height, avoidance::Color color)
{
  gz::msgs::EntityFactory request;
  request.set_sdf(avoidance::obstacle_sdf(shape, height, color));
  set_pose(request, shape, height / 2);
  gz::msgs::Boolean reply;
  bool result = false;
  answered_ = node_.Request("/world/" + world_ + "/create", request, GZ_TIMEOUT_MS, reply, result);
  return answered_ && result && reply.data();
}

bool Spawner::spawn_model(const Shape & shape, const std::string & model)
{
  gz::msgs::EntityFactory request;
  request.set_sdf_filename("model://" + model);
  set_pose(request, shape, 0.0);
  gz::msgs::Boolean reply;
  bool result = false;
  answered_ = node_.Request("/world/" + world_ + "/create", request, GZ_TIMEOUT_MS, reply, result);
  return answered_ && result && reply.data();
}

bool Spawner::remove(const std::string & name)
{
  gz::msgs::Entity request;
  request.set_name(name);
  request.set_type(gz::msgs::Entity::MODEL);
  gz::msgs::Boolean reply;
  bool result = false;
  answered_ = node_.Request("/world/" + world_ + "/remove", request, GZ_TIMEOUT_MS, reply, result);
  return answered_ && result && reply.data();
}
}  // namespace go2_sim_tools

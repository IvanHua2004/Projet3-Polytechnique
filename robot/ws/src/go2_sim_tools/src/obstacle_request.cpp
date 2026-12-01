// Copyright 2026 INF3995-102
#include "go2_sim_tools/obstacle_request.hpp"

#include <algorithm>
#include <cctype>
#include <exception>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace go2_sim_tools
{
namespace bridge
{
namespace
{
double or_default(double value, double fallback)
{
  return value == 0.0 ? fallback : value;
}

std::string listed(const std::vector<std::string> & names)
{
  std::string text;
  for (const std::string & name : names) {
    text += (text.empty() ? "" : ", ") +
      (name.empty() ? std::string("celui sans namespace") : name);
  }
  return text;
}

bool named_after(const std::string & name, const std::string & model)
{
  if (name == model) {
    return true;
  }
  const std::string prefix = model + "_";
  return name.size() > prefix.size() && name.compare(0, prefix.size(), prefix) == 0 &&
         std::all_of(
    name.begin() + prefix.size(), name.end(), [](unsigned char c) {return std::isdigit(c);});
}
}  // namespace

std::optional<Shape> panel_obstacle(const std::string & name, double x, double y, double yaw)
{
  if (named_after(name, PANEL_BOX)) {
    return Shape::box(name, x, y, DEFAULT_SIZE, DEFAULT_SIZE, yaw);
  }
  if (named_after(name, PANEL_CYLINDER)) {
    return Shape::cylinder(name, x, y, DEFAULT_SIZE / 2);
  }
  return std::nullopt;
}

Placement place(
  const Request & request, const std::vector<avoidance::Sample> & robot, const World & world,
  const std::vector<Point> & robots, const std::vector<Shape> & dropped,
  const std::string & name)
{
  Placement result;
  const bool modelled = !request.model.empty();
  const std::string shape = request.shape.empty() ? "box" : request.shape;
  const double size = modelled ? 2 * request.model_reach : or_default(request.size, DEFAULT_SIZE);
  const double height = or_default(request.height, DEFAULT_HEIGHT);
  const double lead = or_default(request.lead, DEFAULT_LEAD);
  if (modelled && request.model_reach <= 0.0) {
    result.reason = "aucun modèle " + request.model + " à poser : introuvable, ou sans "
      "collision en boîte ou en cylindre posée au sol";
    return result;
  }
  if (!modelled && shape != "box" && shape != "cylinder") {
    result.reason = "la forme doit être box ou cylinder, pas " + shape;
    return result;
  }
  const auto color = avoidance::parse_color(request.color);
  if (!modelled && !color) {
    result.reason = "la couleur doit être red, green, blue, yellow, orange, purple, white, black, "
      "grey ou #rrggbb, pas " + request.color;
    return result;
  }
  if (size < 0.0 || height < 0.0 || lead < 0.0) {
    result.reason = "la taille, la hauteur et l'avance ne peuvent pas être négatives";
    return result;
  }

  double x = request.x;
  double y = request.y;
  double yaw = 0.0;
  if (!request.at_position) {
    if (robot.empty()) {
      result.reason = "pas encore de position de ce robot";
      return result;
    }
    if (!request.force && lead < avoidance::KEEP_AWAY) {
      result.reason = "l'avance doit être d'au moins " + fixed(avoidance::KEEP_AWAY, 1) +
        " m, sinon l'obstacle tombe sur le robot ; force passe outre";
      return result;
    }
    const avoidance::Sample & here = robot.back();
    yaw = avoidance::travel_heading(robot, 1.0, MIN_TRAVEL).value_or(here.yaw);
    std::tie(x, y) = avoidance::drop_point(here.x, here.y, yaw, lead, request.offset, size);
  }

  // A model is kept clear as the disc it turns in.
  const Shape candidate = modelled || shape == "cylinder" ?
    Shape::cylinder(name, x, y, size / 2) :
    Shape::box(name, x, y, size, size, yaw);
  for (const Point & position : robots) {
    if (candidate.hits(position.first, position.second, ON_A_ROBOT)) {
      result.reason = "refusé en (" + fixed(x, 2) + ", " + fixed(y, 2) +
        ") : il tomberait sur un robot, ce que force n'autorise pas";
      return result;
    }
  }
  if (!request.force) {
    const std::string blocker =
      avoidance::drop_blocker(candidate, world, robots, dropped, avoidance::KEEP_AWAY);
    if (!blocker.empty()) {
      result.reason = "refusé en (" + fixed(x, 2) + ", " + fixed(y, 2) + ") : " + blocker +
        " ; force passe outre les règles de placement";
      return result;
    }
  }
  result.shape = candidate;
  result.height = height;
  result.color = color.value_or(avoidance::DEFAULT_COLOR);
  result.model = request.model;
  return result;
}

std::pair<std::optional<std::string>, std::string> choose_robot(
  const std::string & robot_id, const std::vector<std::string> & known)
{
  if (!robot_id.empty()) {
    if (std::find(known.begin(), known.end(), robot_id) != known.end()) {
      return {robot_id, ""};
    }
    return {std::nullopt, "aucun robot " + robot_id + " en marche" +
      (known.empty() ? std::string() : " ; en marche : " + listed(known))};
  }
  if (known.size() == 1) {
    return {known.front(), ""};
  }
  if (known.empty()) {
    return {std::nullopt, "aucun robot en marche : pas encore de topic odom/ground_truth"};
  }
  return {std::nullopt, "plusieurs robots en marche (" + listed(known) + ") : précisez robot_id"};
}

std::string Registry::candidate(int skip) const
{
  int number = counter_;
  std::string name;
  for (int found = -1; found < skip; ) {
    name = "obstacle_" + std::to_string(++number);
    if (!holds(name)) {
      ++found;
    }
  }
  return name;
}

void Registry::add(const Shape & shape)
{
  shapes_.push_back(shape);
  const std::string prefix = "obstacle_";
  if (shape.name.rfind(prefix, 0) == 0) {
    try {
      counter_ = std::max(counter_, std::stoi(shape.name.substr(prefix.size())));
    } catch (const std::exception &) {
    }
  }
}

void Registry::forget(const std::string & name)
{
  shapes_.erase(
    std::remove_if(
      shapes_.begin(), shapes_.end(), [&](const Shape & shape) {return shape.name == name;}),
    shapes_.end());
}

std::pair<std::vector<std::string>, std::string> Registry::to_remove(
  const std::string & name, const std::vector<Shape> & panel) const
{
  std::vector<std::string> names;
  for (const auto * shapes : {&shapes_, &panel}) {
    for (const Shape & shape : *shapes) {
      if (name.empty() || shape.name == name) {
        names.push_back(shape.name);
      }
    }
  }
  if (!name.empty() && names.empty()) {
    return {{}, "aucun obstacle nommé " + name + " n'a été ajouté ici ni posé dans Gazebo"};
  }
  return {names, ""};
}

bool Registry::holds(const std::string & name) const
{
  return std::any_of(
    shapes_.begin(), shapes_.end(), [&](const Shape & shape) {return shape.name == name;});
}
}  // namespace bridge
}  // namespace go2_sim_tools

// Copyright 2026 INF3995-102
#include "go2_sim_tools/avoidance.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace go2_sim_tools
{
namespace avoidance
{
double wrap(double angle)
{
  double folded = std::fmod(angle + M_PI, 2 * M_PI);
  if (folded < 0) {
    folded += 2 * M_PI;
  }
  return folded - M_PI;
}

double extent(const Shape & shape)
{
  return shape.kind == Shape::Kind::CYLINDER ? 2 * shape.radius : shape.size_x;
}

std::pair<double, double> drop_point(
  double x, double y, double heading, double lead, double offset, double depth)
{
  const double along = lead + depth / 2;
  return {
    x + along * std::cos(heading) - offset * std::sin(heading),
    y + along * std::sin(heading) + offset * std::cos(heading)};
}

std::optional<double> travel_heading(
  const std::vector<Sample> & samples, double window, double min_distance)
{
  if (samples.empty()) {
    return std::nullopt;
  }
  const Sample & last = samples.back();
  const auto first = std::find_if(
    samples.begin(), samples.end(),
    [&](const Sample & s) {return s.t >= last.t - window;});
  const double dx = last.x - first->x;
  const double dy = last.y - first->y;
  if (std::hypot(dx, dy) < min_distance) {
    return std::nullopt;
  }
  return std::atan2(dy, dx);
}

std::optional<Point> ahead_on_path(
  const std::vector<Point> & path, double x, double y, double distance)
{
  if (path.empty()) {
    return std::nullopt;
  }
  std::size_t nearest = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].first - x, path[i].second - y) <
      std::hypot(path[nearest].first - x, path[nearest].second - y))
    {
      nearest = i;
    }
  }
  double left = distance;
  for (std::size_t i = nearest; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1].first - path[i].first;
    const double dy = path[i + 1].second - path[i].second;
    const double step = std::hypot(dx, dy);
    if (step >= left && step > 0.0) {
      return Point{path[i].first + dx * left / step, path[i].second + dy * left / step};
    }
    left -= step;
  }
  return path.back();
}

double clearance(const Shape & shape, double x, double y)
{
  if (shape.kind == Shape::Kind::CYLINDER) {
    return std::hypot(x - shape.x, y - shape.y) - shape.radius;
  }
  const auto [along, across] = along_across(shape.x, shape.y, shape.yaw, x, y);
  const double gap_x = std::abs(along) - shape.size_x / 2;
  const double gap_y = std::abs(across) - shape.size_y / 2;
  if (gap_x <= 0 && gap_y <= 0) {
    return std::max(gap_x, gap_y);
  }
  return std::hypot(std::max(gap_x, 0.0), std::max(gap_y, 0.0));
}

std::pair<double, double> along_across(
  double origin_x, double origin_y, double heading, double x, double y)
{
  const double dx = x - origin_x;
  const double dy = y - origin_y;
  const double cos = std::cos(heading);
  const double sin = std::sin(heading);
  return {dx * cos + dy * sin, -dx * sin + dy * cos};
}

std::optional<double> passed_at(const std::vector<Sample> & samples, const Drop & drop)
{
  const double centre =
    along_across(drop.x, drop.y, drop.heading, drop.shape.x, drop.shape.y).first;
  const double far = centre + extent(drop.shape) / 2;
  for (const Sample & s : samples) {
    if (s.t >= drop.t && along_across(drop.x, drop.y, drop.heading, s.x, s.y).first > far) {
      return s.t;
    }
  }
  return std::nullopt;
}

double longest_halt(
  const std::vector<Sample> & samples, double start, double end,
  double threshold, double window)
{
  double longest = 0.0;
  std::optional<double> since;
  std::size_t back = 0;
  for (const Sample & s : samples) {
    while (samples[back].t < s.t - window) {
      ++back;
    }
    if (s.t < start || s.t > end) {
      continue;
    }
    const Sample & before = samples[back];
    const double elapsed = s.t - before.t;
    const double speed = elapsed > 0 ?
      std::hypot(s.x - before.x, s.y - before.y) / elapsed : threshold;
    if (speed < threshold) {
      if (!since) {
        since = s.t;
      }
      longest = std::max(longest, s.t - *since);
    } else {
      since.reset();
    }
  }
  return longest;
}

std::optional<double> onset_clearance(
  const std::vector<Sample> & samples, const Drop & drop, double offset)
{
  for (const Sample & s : samples) {
    if (s.t >= drop.t &&
      std::abs(along_across(drop.x, drop.y, drop.heading, s.x, s.y).second) > offset)
    {
      return clearance(drop.shape, s.x, s.y);
    }
  }
  return std::nullopt;
}

double time_in(
  const std::vector<Transition> & transitions, int action, double start, double end)
{
  double total = 0.0;
  int state = DO_NOTHING;
  double since = start;
  for (const Transition & transition : transitions) {
    if (transition.t >= end) {
      break;
    }
    if (transition.t > start) {
      if (state == action) {
        total += transition.t - since;
      }
      since = transition.t;
    }
    state = transition.action;
  }
  if (state == action) {
    total += end - since;
  }
  return total;
}

Metrics score(
  const std::vector<Sample> & samples, const std::vector<Transition> & transitions,
  const Drop & drop, double end, const std::string & outcome, int recoveries)
{
  const std::optional<double> passed = passed_at(samples, drop);
  const double window_end = passed ? *passed : end;
  Metrics metrics;
  metrics.outcome = outcome;
  metrics.recoveries = recoveries;
  metrics.got_past = passed.has_value();
  metrics.longest_halt = longest_halt(samples, drop.t, window_end);
  metrics.stop_time = time_in(transitions, STOP, drop.t, window_end);
  metrics.approach_time = time_in(transitions, APPROACH, drop.t, window_end);
  for (const Sample & s : samples) {
    if (s.t >= drop.t) {
      const double here = clearance(drop.shape, s.x, s.y);
      metrics.min_clearance = metrics.min_clearance ? std::min(*metrics.min_clearance, here) : here;
    }
  }
  metrics.onset_clearance = onset_clearance(samples, drop);
  return metrics;
}

std::vector<std::string> failures(const Metrics & metrics)
{
  std::vector<std::string> reasons;
  if (metrics.outcome != "reached") {
    reasons.push_back(metrics.outcome);
  }
  if (metrics.recoveries > 0) {
    reasons.push_back(std::to_string(metrics.recoveries) + " recoveries");
  }
  if (!metrics.got_past) {
    reasons.push_back("never got past the obstacle");
  }
  if (metrics.longest_halt > MAX_HALT) {
    reasons.push_back("stood still " + fixed(metrics.longest_halt, 1) + " s");
  }
  if (metrics.stop_time > 0) {
    reasons.push_back("collision monitor stopped it");
  }
  if (!metrics.min_clearance) {
    reasons.push_back("no clearance recorded");
  } else if (*metrics.min_clearance < MIN_CLEARANCE) {
    reasons.push_back("came within " + fixed(*metrics.min_clearance, 2) + " m");
  }
  if (!metrics.onset_clearance) {
    reasons.push_back("never dodged");
  } else if (*metrics.onset_clearance < MIN_ONSET_CLEARANCE) {
    reasons.push_back("dodged late, " + fixed(*metrics.onset_clearance, 2) + " m out");
  }
  return reasons;
}

namespace
{
std::size_t reachable_cells(World world, const std::vector<Shape> & extra, Point robot)
{
  world.shapes.insert(world.shapes.end(), extra.begin(), extra.end());
  Floor floor(std::move(world));
  const Floor::Grid & seen = floor.reachable_from(robot);
  std::size_t count = 0;
  for (const auto & column : seen) {
    count += std::count(column.begin(), column.end(), true);
  }
  return count;
}
}  // namespace

bool seals_passage(
  const World & world, const std::vector<Shape> & dropped, const Shape & candidate, Point robot)
{
  const std::size_t before = reachable_cells(world, dropped, robot);
  std::vector<Shape> with = dropped;
  with.push_back(candidate);
  const std::size_t after = reachable_cells(world, with, robot);
  // The candidate's own padded footprint, with half as much again for the
  // rasterisation round its edges: losing more than that means floor beyond it.
  const double side = extent(candidate) + 2 * ROBOT_RADIUS;
  const double allowance = 1.5 * side * side / (GRID_RESOLUTION * GRID_RESOLUTION);
  return before > after && static_cast<double>(before - after) > allowance;
}

std::string drop_blocker(
  const Shape & candidate, const World & world, const std::vector<Point> & robots,
  const std::vector<Shape> & dropped, double keep_away)
{
  const double half = extent(candidate) / 2;
  if (std::abs(candidate.x - world.center_x) > world.half_x - half ||
    std::abs(candidate.y - world.center_y) > world.half_y - half)
  {
    return "hors des murs du monde";
  }
  for (const Shape & shape : world.shapes) {
    if (is_wall(shape) ? overlaps(candidate, shape) : overlaps(candidate, shape, MIN_CORRIDOR)) {
      return (is_wall(shape) ? "contre " : "à moins de " + fixed(MIN_CORRIDOR, 1) + " m de ") +
             shape.name;
    }
  }
  for (const Shape & shape : dropped) {
    if (overlaps(candidate, shape, MIN_CORRIDOR)) {
      return "à moins de " + fixed(MIN_CORRIDOR, 1) + " m de " + shape.name;
    }
  }
  for (const Point & robot : robots) {
    if (candidate.hits(robot.first, robot.second, keep_away)) {
      return "trop près d'un robot";
    }
  }
  for (const Point & robot : robots) {
    if (seals_passage(world, dropped, candidate, robot)) {
      return "bloquerait un passage";
    }
  }
  return "";
}

double draw_between(const std::vector<double> & values, std::mt19937 & generator)
{
  const auto [lo, hi] = std::minmax_element(values.begin(), values.end());
  if (*lo == *hi) {
    return *lo;
  }
  return std::uniform_real_distribution<double>(*lo, *hi)(generator);
}

std::optional<Color> parse_color(const std::string & text)
{
  std::string name;
  for (char c : text) {
    name += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (name.empty()) {
    return DEFAULT_COLOR;
  }
  if (name.size() == 7 && name[0] == '#' &&
    name.find_first_not_of("0123456789abcdef", 1) == std::string::npos)
  {
    auto part = [&](int at) {return std::stoi(name.substr(at, 2), nullptr, 16) / 255.0;};
    return Color{part(1), part(3), part(5)};
  }
  static const std::map<std::string, Color> NAMED = {
    {"red", {0.8, 0.1, 0.1}}, {"green", {0.1, 0.6, 0.1}}, {"blue", {0.1, 0.3, 0.9}},
    {"yellow", {0.9, 0.8, 0.1}}, {"orange", DEFAULT_COLOR}, {"purple", {0.5, 0.2, 0.7}},
    {"white", {0.95, 0.95, 0.95}}, {"black", {0.05, 0.05, 0.05}}, {"grey", {0.5, 0.5, 0.5}},
    {"gray", {0.5, 0.5, 0.5}}};
  const auto found = NAMED.find(name);
  if (found == NAMED.end()) {
    return std::nullopt;
  }
  return found->second;
}

std::string obstacle_sdf(const Shape & shape, double height, Color color)
{
  std::ostringstream geometry;
  if (shape.kind == Shape::Kind::CYLINDER) {
    geometry << "<cylinder><radius>" << shape.radius << "</radius><length>" << height <<
      "</length></cylinder>";
  } else {
    geometry << "<box><size>" << shape.size_x << " " << shape.size_y << " " << height <<
      "</size></box>";
  }
  std::ostringstream rgba;
  rgba << color.r << " " << color.g << " " << color.b << " 1";
  const std::string material =
    "<ambient>" + rgba.str() + "</ambient><diffuse>" + rgba.str() + "</diffuse>";
  return "<sdf version=\"1.9\"><model name=\"" + shape.name + "\">"
         "<static>true</static><link name=\"link\">"
         "<collision name=\"collision\"><geometry>" + geometry.str() + "</geometry></collision>"
         "<visual name=\"visual\"><geometry>" + geometry.str() + "</geometry>"
         "<material>" + material + "</material></visual>"
         "</link></model></sdf>";
}

}  // namespace avoidance
}  // namespace go2_sim_tools

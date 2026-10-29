// Copyright 2026 INF3995-102
//
// Send the robot to one point, checking first that it can get there.
//
//   ros2 run go2_sim_tools go_to --world W --suggest       reachable points in W
//   ros2 run go2_sim_tools go_to --world W --x -3.1 --y 0.5
//   ros2 run go2_sim_tools go_to --x 2.0 --y 1.0           unchecked, as on the robot
//
// With --world it refuses a goal inside an obstacle, or walled off from the
// robot, and says why, instead of letting Nav2 answer 208 with no reason. It
// exits non-zero on anything but "reached", so it scripts.

#include <cstdio>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "go2_sim_tools/command_line.hpp"
#include "go2_sim_tools/navigator.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace
{
using go2_sim_tools::CommandLine;
using go2_sim_tools::fixed;

int suggest(go2_sim_tools::Floor & floor, go2_sim_tools::Point origin)
{
  const auto points = floor.waypoints(origin);
  if (points.empty()) {
    std::cerr << "go_to: no reachable point found; is --world the right file?" << std::endl;
    return 1;
  }
  std::cout << "go_to: " << points.size() << " reachable points, from nearest to (" <<
    fixed(origin.first, 1) << ", " << fixed(origin.second, 1) << "):" << std::endl;
  for (const auto & [x, y] : points) {
    std::cout << "  --x " << fixed(x, 1) << " --y " << fixed(y, 1) << std::endl;
  }
  return 0;
}

int run(const CommandLine & cli)
{
  std::optional<go2_sim_tools::Floor> floor;
  if (cli.has("world")) {
    try {
      floor.emplace(cli.text("world"));
    } catch (const std::exception & error) {
      std::cerr << "go_to: cannot read the world " << cli.text("world") << ": " << error.what() <<
        std::endl;
      return 1;
    }
  }

  if (cli.on("suggest")) {
    if (!floor) {
      std::cerr << "go_to: error: --suggest needs --world" << std::endl;
      return 2;
    }
    return suggest(*floor, cli.point("from"));
  }
  if (!cli.has("x") || !cli.has("y")) {
    std::cerr << "go_to: error: give both --x and --y, or --suggest to see the options" <<
      std::endl;
    return 2;
  }
  const double x = cli.number("x");
  const double y = cli.number("y");

  auto node = std::make_shared<go2_sim_tools::Navigator>("go_to");
  if (!node->wait_until_settled()) {
    std::cerr << "go_to: the robot never settled; is the simulation running?" << std::endl;
    return 1;
  }
  if (floor) {
    const auto here = node->position().value_or(cli.point("from"));
    const auto [ok, reason] = floor->status(x, y, here);
    std::cout << "go_to: " << reason << std::endl;
    if (!ok) {
      std::cerr << "go_to: refusing to send this goal. Run --suggest for points that work." <<
        std::endl;
      return 1;
    }
  }
  const std::string outcome = node->go(x, y, cli.number("timeout"));
  std::cout << "go_to: (" << fixed(x, 1) << ", " << fixed(y, 1) << ") " << outcome << std::endl;
  return outcome == "reached" ? 0 : 1;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::vector<std::string> args;
  try {
    args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "go_to: error: " << error.what() << std::endl;
    return 2;
  }
  CommandLine cli("go_to", "Send the robot to one point, checking first that it can get there.");
  cli.add("x", CommandLine::Kind::NUMBER, "goal x, in the map frame");
  cli.add("y", CommandLine::Kind::NUMBER, "goal y, in the map frame");
  cli.add(
    "world", CommandLine::Kind::TEXT,
    "the .sdf currently running in Gazebo. Without it the goal is sent unchecked, which is "
    "what the physical robot needs.");
  cli.add(
    "suggest", CommandLine::Kind::SWITCH,
    "print reachable points and exit. Pure geometry, so it works before the simulation is up.");
  cli.add(
    "from", CommandLine::Kind::POINT,
    "where to measure reachability from when suggesting. Defaults to the spawn.", {"0,0"});
  cli.add(
    "timeout", CommandLine::Kind::NUMBER, "seconds to allow before cancelling the goal",
    {"120"});

  const int code = cli.parse({args.begin() + 1, args.end()}) ? run(cli) : cli.exit_code();
  rclcpp::shutdown();
  return code;
}

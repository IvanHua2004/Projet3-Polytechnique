// Copyright 2026 INF3995-102
//
// Tour a world with Nav2 goals and save the map that comes out.
//
//   ros2 run go2_sim_tools map_world --world W
//   ros2 run go2_sim_tools map_world --world W --output /home/ws/src/go2_nav/maps/name
//
// The map goes to /home/ws/trials/maps/<world>_<time>.pgm and .yaml, or to
// --output: a relative name lands in that same git-ignored folder. It is the
// reference compare_maps checks an exploration's maps against.
//
// The waypoints come from the world file, so this only works in simulation. The
// saved map yaml records which world it was toured on, and nav.launch.py
// refuses to start if the world it is given disagrees.

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "go2_sim_tools/command_line.hpp"
#include "go2_sim_tools/navigator.hpp"
#include "go2_sim_tools/trial_files.hpp"
#include "go2_sim_tools/world_geometry.hpp"

extern char ** environ;

namespace
{
using go2_sim_tools::CommandLine;

int run_command(const std::vector<std::string> & command)
{
  std::vector<char *> argv;
  for (const std::string & word : command) {
    argv.push_back(const_cast<char *>(word.c_str()));
  }
  argv.push_back(nullptr);
  pid_t child = 0;
  if (posix_spawnp(&child, argv[0], nullptr, nullptr, argv.data(), environ) != 0) {
    return -1;
  }
  int status = 0;
  if (waitpid(child, &status, 0) < 0 || !WIFEXITED(status)) {
    return -1;
  }
  return WEXITSTATUS(status);
}

// Record which world a map was toured on, as a comment map_server ignores.
void stamp(const std::string & map_yaml, const std::string & world)
{
  std::ostringstream body;
  body << std::ifstream(map_yaml).rdbuf();
  std::ofstream out(map_yaml, std::ios::trunc);
  out << "# world: " << std::filesystem::absolute(world).string() << "\n" <<
    "# Written by ros2 run go2_sim_tools map_world. nav.launch.py\n" <<
    "# refuses to start if the world it is given disagrees.\n" <<
    body.str();
}

std::string line(std::size_t index, std::size_t count, double x, double y, const std::string & how)
{
  char text[128];
  std::snprintf(
    text, sizeof(text), "  %2zu/%zu  (%5.1f, %5.1f)  %s", index, count, x, y, how.c_str());
  return text;
}

int run(const CommandLine & cli)
{
  const std::string world = cli.text("world");
  std::string output;
  try {
    output = go2_sim_tools::trial_file(
      cli.has("output") ? cli.text("output") :
      go2_sim_tools::default_trial_name(std::filesystem::path(world).stem().string(), ""),
      go2_sim_tools::MAPS_DIR);
  } catch (const std::filesystem::filesystem_error & error) {
    std::cerr << "map_world: cannot create the folder for the map: " << error.what() << std::endl;
    return 1;
  }
  std::vector<go2_sim_tools::Point> points;
  try {
    points = go2_sim_tools::Floor(world).waypoints();
  } catch (const std::exception & error) {
    std::cerr << "map_world: cannot read the world " << world << ": " << error.what() << std::endl;
    return 1;
  }
  if (points.size() < 3) {
    std::cerr << "map_world: only " << points.size() << " waypoints in " << world <<
      "; the world is too cramped to tour" << std::endl;
    return 1;
  }
  std::cout << "map_world: " << points.size() << " waypoints" << std::endl;

  std::size_t reached = 0;
  {
    auto node = std::make_shared<go2_sim_tools::Navigator>("map_world");
    if (!node->wait_until_settled()) {
      std::cerr << "map_world: the robot never settled; is the simulation running?" << std::endl;
      return 1;
    }
    for (std::size_t index = 1; index <= points.size() && rclcpp::ok(); ++index) {
      const auto [x, y] = points[index - 1];
      const std::string outcome = node->go(x, y, cli.number("goal-timeout"));
      std::cout << line(index, points.size(), x, y, outcome) << std::endl;
      reached += outcome == "reached";
      if (outcome == "fell") {
        std::cerr << "map_world: the robot is down, stopping the tour" << std::endl;
        break;
      }
    }
  }
  std::cout << "map_world: " << reached << "/" << points.size() <<
    " waypoints reached, saving" << std::endl;

  if (run_command(
      {"ros2", "run", "nav2_map_server", "map_saver_cli", "-f", output,
        "--ros-args", "-p", "save_map_timeout:=15.0"}) != 0)
  {
    std::cerr << "map_world: map_saver_cli failed" << std::endl;
    return 1;
  }
  stamp(output + ".yaml", world);
  std::cout << "map_world: wrote " << output << ".pgm and " << output << ".yaml\n" <<
    "  navigate it with:\n" <<
    "    ros2 launch go2_bringup nav.launch.py \\\n" <<
    "      world:=" << std::filesystem::absolute(world).string() << " map:=" << output <<
    ".yaml" << std::endl;
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::vector<std::string> args;
  try {
    args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "map_world: error: " << error.what() << std::endl;
    return 2;
  }
  CommandLine cli("map_world", "Tour a world with Nav2 goals and save the map that comes out.");
  cli.add("world", CommandLine::Kind::TEXT, "the .sdf currently running in Gazebo");
  cli.add(
    "output", CommandLine::Kind::TEXT,
    "map path without .pgm or .yaml; a relative one is inside " +
    std::string(go2_sim_tools::MAPS_DIR) + ". Default: <world>_<time> there");
  cli.add(
    "goal-timeout", CommandLine::Kind::NUMBER, "seconds to allow per waypoint", {"120"});

  int code = 0;
  if (!cli.parse({args.begin() + 1, args.end()})) {
    code = cli.exit_code();
  } else if (!cli.has("world")) {
    std::cerr << "map_world: error: --world is required" << std::endl;
    code = 2;
  } else {
    code = run(cli);
  }
  rclcpp::shutdown();
  return code;
}

// Copyright 2026 INF3995-102
//
// Compare the maps frontier exploration built with the reference map_world
// made of the same world.
//
//   ros2 run go2_nav compare_maps --reference world_20261023_101500.yaml \
//     --robots go2_1 go2_2 --image explored.ppm
//
// A bare map name is looked up in /home/ws/trials/maps, where map_world saves.
// Results go to /home/ws/trials/csv, the picture to /home/ws/trials/images.
//
// map_world tours a world knowing its layout, so its map is what a complete
// SLAM map of that world looks like. This reads the robots' live maps, or
// saved ones with --map, places each in the reference's frame (live maps
// through TF, saved ones at --offset), and reports how much of the reference's
// floor they cover and whether their walls sit where its walls do. The
// reference must come from the same world file, with map_world's robot
// spawned at the origin, as slam.launch.py spawns it.

#include <rcutils/logging.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nav2_map_server/map_io.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/command_line.hpp"
#include "go2_nav/map_compare.hpp"
#include "go2_nav/trial_files.hpp"
#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
namespace
{
using namespace std::chrono_literals;
using maps::Grid;
using maps::Placed;
using maps::Pose;

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  return yaw;
}

Grid grid_of(const nav_msgs::msg::OccupancyGrid & msg)
{
  Grid grid;
  grid.resolution = msg.info.resolution;
  grid.origin_x = msg.info.origin.position.x;
  grid.origin_y = msg.info.origin.position.y;
  grid.origin_yaw = yaw_of(msg.info.origin.orientation);
  grid.width = static_cast<int>(msg.info.width);
  grid.height = static_cast<int>(msg.info.height);
  grid.data = msg.data;
  return grid;
}

std::optional<Grid> load(const std::string & yaml)
{
  nav_msgs::msg::OccupancyGrid msg;
  try {
    if (nav2_map_server::loadMapFromYaml(yaml, msg) != nav2_map_server::LOAD_MAP_SUCCESS) {
      return std::nullopt;
    }
  } catch (const std::exception &) {
    return std::nullopt;
  }
  return grid_of(msg);
}

std::string percent(double ratio)
{
  return fixed(100.0 * ratio, 1) + " %";
}

// The robots' live maps, each placed in the shared map frame through TF.
class LiveMaps : public rclcpp::Node
{
public:
  explicit LiveMaps(const std::vector<std::string> & robots)
  : Node("compare_maps"), buffer_(get_clock()), listener_(buffer_)
  {
    const rclcpp::QoS latched = rclcpp::QoS(1).transient_local().reliable();
    for (const std::string & robot : robots) {
      const std::string topic = robot.empty() ? "/map" : "/" + robot + "/map";
      subscriptions_.push_back(
        create_subscription<nav_msgs::msg::OccupancyGrid>(
          topic, latched,
          [this, robot](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {grids_[robot] = msg;}));
    }
  }

  // One placed map per robot, or the name of the first that never came.
  std::pair<std::vector<std::pair<std::string, Placed>>, std::string> collect(
    const std::vector<std::string> & robots, double wait)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
    std::vector<std::pair<std::string, Placed>> placed;
    for (const std::string & robot : robots) {
      std::optional<Pose> pose;
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(get_node_base_interface());
        if (grids_.count(robot)) {
          pose = where(grids_[robot]->header.frame_id);
          if (pose) {
            break;
          }
        }
        std::this_thread::sleep_for(50ms);
      }
      if (!pose) {
        return {{}, robot.empty() ? std::string("the robot") : robot};
      }
      placed.push_back({robot, Placed{grid_of(*grids_[robot]), *pose}});
    }
    return {placed, ""};
  }

private:
  // Where frame sits in the shared map frame; the identity for that frame
  // itself, which is all a single robot has.
  std::optional<Pose> where(const std::string & frame)
  {
    if (frame.empty() || frame == "map") {
      return Pose{};
    }
    try {
      const auto t = buffer_.lookupTransform("map", frame, tf2::TimePointZero).transform;
      return Pose{t.translation.x, t.translation.y, yaw_of(t.rotation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr> subscriptions_;
  std::map<std::string, nav_msgs::msg::OccupancyGrid::ConstSharedPtr> grids_;
};

int run(const CommandLine & cli)
{
  const std::string reference_file = trial_input(cli.text("reference"));
  const auto reference = load(reference_file);
  if (!reference) {
    std::cerr << "compare_maps: cannot load the reference map " << reference_file << std::endl;
    return 1;
  }

  // Name and placement of every map to compare.
  std::vector<std::pair<std::string, Placed>> placed;
  if (cli.has("map")) {
    const auto files = cli.texts("map");
    const auto offsets = cli.points("offset");
    if (offsets.size() != 1 && offsets.size() != files.size()) {
      std::cerr << "compare_maps: give one --offset, or one per --map" << std::endl;
      return 2;
    }
    for (std::size_t i = 0; i < files.size(); ++i) {
      const auto grid = load(trial_input(files[i]));
      if (!grid) {
        std::cerr << "compare_maps: cannot load the map " << trial_input(files[i]) << std::endl;
        return 1;
      }
      const Point offset = offsets[offsets.size() == 1 ? 0 : i];
      placed.push_back({files[i], Placed{*grid, Pose{offset.first, offset.second, 0.0}}});
    }
  } else {
    std::vector<std::string> robots = cli.texts("robots");
    if (robots.empty()) {
      robots.push_back("");
    }
    auto node = std::make_shared<LiveMaps>(robots);
    auto [live, missing] = node->collect(robots, cli.number("wait"));
    if (!missing.empty()) {
      std::cerr << "compare_maps: no map, or no transform to the map frame, from " << missing <<
        " within " << fixed(cli.number("wait"), 0) << " s; is it running?" << std::endl;
      return 1;
    }
    for (auto & [robot, map] : live) {
      placed.push_back({robot.empty() ? std::string("the robot") : robot, map});
    }
  }

  const double tolerance = cli.number("tolerance");
  std::vector<Placed> all;
  for (const auto & [name, map] : placed) {
    all.push_back(map);
  }
  const maps::Comparison together = maps::compare(*reference, all, tolerance);
  const auto & c = together;
  std::cout << "compare_maps: against " << reference_file << ", walls matched within " <<
    fixed(tolerance, 2) << " m\n" <<
    "  floor explored   " << percent(c.ratio(c.floor_explored, c.reference_free)) <<
    " of the reference's free floor, " << fixed(c.floor_missed * c.cell_area, 1) <<
    " m2 still unknown\n" <<
    "  walls found      " << percent(c.ratio(c.walls_found, c.reference_walls)) <<
    " of the reference's walls\n" <<
    "  walls confirmed  " << percent(c.ratio(c.walls_confirmed, c.mapped_walls)) <<
    " of the mapped walls are in the reference\n";
  std::vector<double> alone;
  if (placed.size() > 1) {
    for (const auto & [name, map] : placed) {
      const maps::Comparison one = maps::compare(*reference, {map}, tolerance);
      alone.push_back(one.ratio(one.floor_explored, one.reference_free));
      std::cout << "  " << name << " alone: floor explored " << percent(alone.back()) << "\n";
    }
  }
  std::cout << std::flush;

  try {
    const std::string csv = trial_file(
      cli.has("csv") ? cli.text("csv") : default_trial_name("compare_maps"));
    std::error_code error;
    const bool fresh = !std::filesystem::exists(csv, error);
    std::ofstream out(csv, std::ios::app);
    if (fresh) {
      out << "reference,maps,tolerance,floor_explored,floor_missed_m2,walls_found,"
        "walls_confirmed\n";
    }
    std::string names;
    for (const auto & [name, map] : placed) {
      names += (names.empty() ? "" : " ") + name;
    }
    out << reference_file << "," << names << "," << fixed(tolerance, 3) << "," <<
      fixed(c.ratio(c.floor_explored, c.reference_free), 4) << "," <<
      fixed(c.floor_missed * c.cell_area, 3) << "," <<
      fixed(c.ratio(c.walls_found, c.reference_walls), 4) << "," <<
      fixed(c.ratio(c.walls_confirmed, c.mapped_walls), 4) << "\n";
    std::cout << "compare_maps: results in " << csv << std::endl;
    if (cli.has("image")) {
      const std::string image = trial_file(cli.text("image"), IMAGES_DIR);
      std::ofstream(image, std::ios::binary) << maps::picture(*reference, all, tolerance);
      std::cout << "compare_maps: picture in " << image << " (white floor both have, orange "
        "floor missed, black walls both have, red walls missed, blue walls only the maps have)" <<
        std::endl;
    }
  } catch (const std::filesystem::filesystem_error & error) {
    std::cerr << "compare_maps: cannot write the results: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
}  // namespace
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  using go2_nav::CommandLine;
  std::vector<std::string> args;
  try {
    args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "compare_maps: error: " << error.what() << std::endl;
    return 2;
  }
  // map_io logs every line of every map file it loads.
  rcutils_logging_set_logger_level("map_io", RCUTILS_LOG_SEVERITY_WARN);
  CommandLine cli(
    "compare_maps",
    "Compare maps made by exploring with the reference map_world made of the same world.");
  cli.add(
    "reference", CommandLine::Kind::TEXT,
    "the .yaml map_world saved for this world; a bare name is looked up in " +
    std::string(go2_nav::MAPS_DIR) + ". Required.");
  cli.add(
    "robots", CommandLine::Kind::TEXT,
    "namespaces of the exploring robots whose live maps to read, as in go2_1 go2_2. None: "
    "the one robot's /map", {}, true);
  cli.add(
    "map", CommandLine::Kind::TEXT,
    "compare these saved .yaml maps instead of live ones, looked up like --reference", {},
    true);
  cli.add(
    "offset", CommandLine::Kind::POINT,
    "with --map, where each map's origin is in the reference: its robot's spawn point. One "
    "for all, or one per map", {"0,0"}, true);
  cli.add(
    "tolerance", CommandLine::Kind::NUMBER,
    "metres a mapped wall may be from the reference's and still match", {"0.10"});
  cli.add(
    "wait", CommandLine::Kind::NUMBER, "seconds to wait for live maps", {"10"});
  cli.add(
    "csv", CommandLine::Kind::TEXT,
    "append the results to this file; a relative path is inside " +
    std::string(go2_nav::CSV_DIR) + ". Default: compare_maps_<time>.csv there");
  cli.add(
    "image", CommandLine::Kind::TEXT,
    "also draw the differences into this .ppm picture; a relative path is inside " +
    std::string(go2_nav::IMAGES_DIR));

  int code = 2;
  if (!cli.parse({args.begin() + 1, args.end()})) {
    code = cli.exit_code();
  } else if (!cli.has("reference")) {
    std::cerr << "compare_maps: error: --reference is required" << std::endl;
  } else if (cli.number("tolerance") < 0 || cli.number("wait") <= 0) {
    std::cerr << "compare_maps: error: --tolerance cannot be negative, and --wait must be "
      "positive" << std::endl;
  } else {
    code = go2_nav::run(cli);
  }
  rclcpp::shutdown();
  return code;
}

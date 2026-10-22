// Copyright 2026 INF3995-102
//
// Drop obstacles in front of robots that are already on their way somewhere,
// exploring for instance, and report how each one was handled.
//
//   ros2 run go2_nav obstacle_drop --world /home/ws/worlds_generated/generated.sdf \
//     --robots go2_1 go2_2 --every 40 --count 6
//
// Unlike obstacle_trial, this sends no goals: whatever is driving the robots
// carries on, and the obstacles land in its way. Every --every seconds it picks
// the next robot that is walking steadily, drops a box --lead metres ahead of
// it, and watches that robot for --watch seconds: how close it came, how long
// it stood still, whether the collision monitor stopped it, whether it fell.
// The obstacles stay, as one added from the dashboard would, unless --remove
// is given. Simulation only: it spawns through Gazebo and reads ground truth.

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nav2_msgs/msg/collision_monitor_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/avoidance.hpp"
#include "go2_nav/command_line.hpp"
#include "go2_nav/navigator.hpp"
#include "go2_nav/spawner.hpp"
#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
namespace
{
using namespace std::chrono_literals;
using avoidance::Sample;
using avoidance::Transition;

// Keep this far from every robot's centre and every earlier obstacle, so a drop
// never lands on a robot and never walls off a corridor with its neighbours.
constexpr double KEEP_AWAY = 1.2;
// A robot has to have covered this much ground in the last second to count as
// walking: one turning on the spot has no direction to drop in front of.
constexpr double MIN_TRAVEL = 0.1;
// Seconds of history kept per robot, enough for its direction of travel.
constexpr double HISTORY = 3.0;

const char HEADER[] =
  "drop,robot,t,robot_x,robot_y,heading,obstacle_x,obstacle_y,closest,longest_stop,"
  "monitor_stop,monitor_approach,got_past,fell\n";

// Everything known about one robot.
struct Robot
{
  std::string name;
  std::deque<Sample> recent;
  std::optional<double> height;
  int monitor{avoidance::DO_NOTHING};
  std::vector<Transition> transitions;
};

// One dropped obstacle, and what its robot did after it appeared.
struct Watch
{
  int number;
  std::string robot;
  avoidance::Drop drop;
  std::vector<Sample> samples;
  bool fell{false};
};
}  // namespace

class ObstacleDrop : public rclcpp::Node
{
public:
  ObstacleDrop(const CommandLine & cli, World world)
  : Node("obstacle_drop", sim_time()), cli_(cli), world_(std::move(world)), spawner_(world_.name)
  {
    std::vector<std::string> names = cli_.texts("robots");
    if (names.empty()) {
      names.push_back("");   // one robot, not namespaced
    }
    for (const std::string & name : names) {
      robots_[name].name = name;
      const std::string prefix = name.empty() ? "" : "/" + name;
      subscriptions_.push_back(
        create_subscription<nav_msgs::msg::Odometry>(
          prefix + "/odom/ground_truth", 10,
          [this, name](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(name, *msg);}));
      subscriptions_.push_back(
        create_subscription<nav2_msgs::msg::CollisionMonitorState>(
          prefix + "/collision_monitor_state", 10,
          [this, name](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr msg) {
            Robot & robot = robots_[name];
            if (msg->action_type != robot.monitor) {
              robot.monitor = msg->action_type;
              robot.transitions.push_back({now_seconds(), robot.monitor});
            }
          }));
      order_.push_back(name);
    }
    executor_.add_node(get_node_base_interface());
  }

  int run()
  {
    if (!wait_for_robots()) {
      std::cerr << "obstacle_drop: no ground truth from every robot; is the simulation running?" <<
        std::endl;
      return 1;
    }
    if (cli_.has("csv")) {
      std::error_code error;
      if (!std::filesystem::exists(cli_.text("csv"), error)) {
        std::ofstream(cli_.text("csv")) << HEADER;
      }
    }
    const int count = cli_.integer("count");
    // Robots that stop walking, finished or stuck, would leave it waiting for
    // a chance to drop forever; past the deadline it only finishes its watches.
    const double deadline = now_seconds() + cli_.number("duration");
    double next = now_seconds() + cli_.number("start-after");
    int falls = 0;
    std::vector<double> closest;
    while (rclcpp::ok()) {
      executor_.spin_once(20ms);
      const double now = now_seconds();
      const bool dropping = dropped_ < count && now < deadline;
      if (!dropping && watches_.empty()) {
        break;
      }
      if (dropping && now >= next) {
        // Try again shortly when nobody is walking or every spot is blocked.
        next = try_drop() ? now + cli_.number("every") : now + 2.0;
      }
      for (auto it = watches_.begin(); it != watches_.end(); ) {
        if (now < it->drop.t + cli_.number("watch")) {
          ++it;
          continue;
        }
        const auto [nearest, fell] = report(*it);
        if (nearest) {
          closest.push_back(*nearest);
        }
        falls += fell;
        if (cli_.on("remove")) {
          spawner_.remove(it->drop.shape.name);
        }
        it = watches_.erase(it);
      }
    }
    std::cout << "obstacle_drop: " << dropped_ << " obstacles dropped";
    if (!closest.empty()) {
      std::cout << ", closest pass " << fixed(*std::min_element(closest.begin(), closest.end()),
          2) <<
        " m";
    }
    std::cout << ", " << falls << " falls" << std::endl;
    return falls == 0 ? 0 : 1;
  }

private:
  static rclcpp::NodeOptions sim_time()
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("use_sim_time", true);
    return options;
  }

  double now_seconds() const
  {
    return get_clock()->now().seconds();
  }

  void on_odom(const std::string & name, const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const auto & v = msg.twist.twist.linear;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const Sample sample{now_seconds(), p.x, p.y, yaw, std::hypot(v.x, v.y)};
    Robot & robot = robots_[name];
    robot.height = p.z;
    robot.recent.push_back(sample);
    while (!robot.recent.empty() && robot.recent.front().t < sample.t - HISTORY) {
      robot.recent.pop_front();
    }
    for (Watch & watch : watches_) {
      if (watch.robot == name) {
        watch.samples.push_back(sample);
        watch.fell = watch.fell || p.z < Navigator::UPRIGHT_HEIGHT;
      }
    }
  }

  bool wait_for_robots()
  {
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_once(100ms);
      const bool all = std::all_of(
        robots_.begin(), robots_.end(),
        [](const auto & entry) {return !entry.second.recent.empty();});
      if (all) {
        return true;
      }
    }
    return false;
  }

  // Drop an obstacle in front of the next robot that is walking; report whether
  // one went down.
  bool try_drop()
  {
    std::vector<Point> positions;
    for (const auto & [name, robot] : robots_) {
      positions.emplace_back(robot.recent.back().x, robot.recent.back().y);
    }
    for (std::size_t tried = 0; tried < order_.size(); ++tried) {
      const std::string name = order_[turn_++ % order_.size()];
      const Robot & robot = robots_[name];
      const bool watched = std::any_of(
        watches_.begin(), watches_.end(), [&](const Watch & w) {return w.robot == name;});
      const auto heading = avoidance::travel_heading(
        std::vector<Sample>(robot.recent.begin(), robot.recent.end()), 1.0, MIN_TRAVEL);
      if (watched || !heading || !robot.height || *robot.height < Navigator::UPRIGHT_HEIGHT) {
        continue;
      }
      const Sample here = robot.recent.back();
      const double size = cli_.number("size");
      const auto [x, y] = avoidance::drop_point(
        here.x, here.y, *heading, cli_.number("lead"), 0.0, size);
      std::vector<Point> others;
      for (const Point & p : positions) {
        if (std::hypot(p.first - here.x, p.second - here.y) > 1e-6) {
          others.push_back(p);
        }
      }
      const std::string blocker = avoidance::drop_blocker(
        x, y, size, world_, others, dropped_shapes_, KEEP_AWAY);
      if (!blocker.empty()) {
        continue;
      }
      const std::string shape_name =
        "dropped_obstacle_" + std::to_string(::getpid()) + "_" + std::to_string(dropped_ + 1);
      const Shape shape = cli_.text("shape") == "cylinder" ?
        Shape::cylinder(shape_name, x, y, size / 2) :
        Shape::box(shape_name, x, y, size, size, *heading);
      if (!spawner_.spawn(shape, cli_.number("height"))) {
        std::cerr << "obstacle_drop: Gazebo refused " << shape_name << std::endl;
        continue;
      }
      ++dropped_;
      dropped_shapes_.push_back(shape);
      watches_.push_back({dropped_, name, {now_seconds(), here.x, here.y, *heading, shape}, {}});
      std::cout << "drop " << dropped_ << ": in front of " << label(name) << " at (" <<
        fixed(x, 2) << ", " << fixed(y, 2) << ")" << std::endl;
      return true;
    }
    return false;
  }

  std::pair<std::optional<double>, bool> report(const Watch & watch)
  {
    const avoidance::Drop & drop = watch.drop;
    const double end = drop.t + cli_.number("watch");
    std::optional<double> nearest;
    for (const Sample & s : watch.samples) {
      const double here = avoidance::clearance(drop.shape, s.x, s.y);
      nearest = nearest ? std::min(*nearest, here) : here;
    }
    const auto & transitions = robots_[watch.robot].transitions;
    const double halt = avoidance::longest_halt(watch.samples, drop.t, end);
    const double stop = avoidance::time_in(transitions, avoidance::STOP, drop.t, end);
    const double approach = avoidance::time_in(transitions, avoidance::APPROACH, drop.t, end);
    const bool past = avoidance::passed_at(watch.samples, drop).has_value();
    std::cout << "drop " << watch.number << ", " << label(watch.robot) << ": closest " <<
      (nearest ? fixed(*nearest, 2) : std::string("-")) << " m, longest stop " << fixed(halt, 1) <<
      " s, collision monitor stop " << fixed(stop, 1) << " s, approach " << fixed(approach, 1) <<
      " s, " << (past ? "went past it" : "turned elsewhere") << (watch.fell ? ", FELL" : "") <<
      std::endl;
    if (cli_.has("csv")) {
      std::ofstream(cli_.text("csv"), std::ios::app) <<
        watch.number << "," << label(watch.robot) << "," << fixed(drop.t, 3) << "," <<
        fixed(drop.x, 3) << "," << fixed(drop.y, 3) << "," << fixed(drop.heading, 3) << "," <<
        fixed(drop.shape.x, 3) << "," << fixed(drop.shape.y, 3) << "," <<
        (nearest ? fixed(*nearest, 3) : std::string("")) << "," << fixed(halt, 3) << "," <<
        fixed(stop, 3) << "," << fixed(approach, 3) << "," << (past ? "true" : "false") << "," <<
        (watch.fell ? "true" : "false") << "\n";
    }
    return {nearest, watch.fell};
  }

  static std::string label(const std::string & name)
  {
    return name.empty() ? "the robot" : name;
  }

  const CommandLine & cli_;
  World world_;
  Spawner spawner_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::map<std::string, Robot> robots_;
  std::vector<std::string> order_;
  std::size_t turn_{0};
  int dropped_{0};
  std::vector<Shape> dropped_shapes_;
  std::vector<Watch> watches_;
};
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  using go2_nav::CommandLine;
  std::vector<std::string> args;
  try {
    args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "obstacle_drop: error: " << error.what() << std::endl;
    return 2;
  }
  CommandLine cli(
    "obstacle_drop",
    "Drop obstacles in front of robots that are already on their way, and report each one.");
  cli.add(
    "world", CommandLine::Kind::TEXT,
    "the .sdf running in Gazebo, for its name and to keep obstacles off its walls. Required.");
  cli.add(
    "robots", CommandLine::Kind::TEXT,
    "namespaces of the robots to drop in front of, as in go2_1 go2_2. None: one robot, "
    "not namespaced", {}, true);
  cli.add("every", CommandLine::Kind::NUMBER, "seconds between drops", {"40"});
  cli.add("count", CommandLine::Kind::INTEGER, "obstacles to drop in all", {"4"});
  cli.add(
    "start-after", CommandLine::Kind::NUMBER, "seconds to wait before the first drop", {"20"});
  cli.add(
    "lead", CommandLine::Kind::NUMBER,
    "metres from the robot's centre to the obstacle's near face", {"1.5"});
  cli.add("shape", CommandLine::Kind::TEXT, "box or cylinder", {"box"});
  cli.add("size", CommandLine::Kind::NUMBER, "box side or cylinder diameter", {"0.5"});
  cli.add("height", CommandLine::Kind::NUMBER, "obstacle height", {"1.0"});
  cli.add(
    "watch", CommandLine::Kind::NUMBER, "seconds to follow the robot after each drop", {"20"});
  cli.add(
    "duration", CommandLine::Kind::NUMBER,
    "seconds after which to stop dropping, whatever the count, then finish the watches", {"600"});
  cli.add(
    "remove", CommandLine::Kind::SWITCH,
    "remove each obstacle once its watch ends, instead of leaving it in the world");
  cli.add("csv", CommandLine::Kind::TEXT, "append one row per drop here");

  int code = 2;
  const bool parsed = cli.parse({args.begin() + 1, args.end()});
  const bool sensible = parsed && cli.integer("count") >= 1 && cli.number("every") > 0 &&
    cli.number("watch") > 0 && cli.number("duration") > 0 && cli.number("size") > 0 &&
    cli.number("height") > 0 &&
    (cli.text("shape") == "box" || cli.text("shape") == "cylinder");
  if (!parsed) {
    code = cli.exit_code();
  } else if (!cli.has("world")) {
    std::cerr << "obstacle_drop: error: --world is required" << std::endl;
  } else if (!sensible) {
    std::cerr << "obstacle_drop: error: --count, --every, --watch, --duration, --size and "
      "--height must be "
      "positive, and --shape box or cylinder" << std::endl;
  } else {
    try {
      go2_nav::World world = go2_nav::read_world(cli.text("world"));
      code = std::make_shared<go2_nav::ObstacleDrop>(cli, std::move(world))->run();
    } catch (const std::exception & error) {
      std::cerr << "obstacle_drop: cannot read the world " << cli.text("world") << ": " <<
        error.what() << std::endl;
      code = 1;
    }
  }
  rclcpp::shutdown();
  return code;
}

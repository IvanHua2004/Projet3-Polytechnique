// Copyright 2026 INF3995-102
//
// Drive at a goal, drop an obstacle in the robot's path, and score the dodge.
//
//   ros2 run go2_nav obstacle_trial --world W --lead 1.0 1.5 2.0 --offset 0.0 0.15 --repeat 2
//   ros2 run go2_nav obstacle_trial --world W --random --repeat 10 --lead 1.0 2.0 \
//     --offset -0.3 0.3 --trigger 0.5 2.0 --shape box cylinder --random-goal
//   ros2 run go2_nav obstacle_trial --world W --at 2.5,0.2 3.0,-0.4 --lead 1.2
//   ros2 run go2_nav obstacle_trial --world W --random-route --repeat 8 --lead 1.0 2.0
//
// Simulation only: the obstacle is spawned through Gazebo and the dodge is
// scored against ground truth. Every trial is two legs. Outbound, the robot
// drives from a start to a goal, and the obstacle appears in front of it, on
// the path Nav2 planned, once it has covered the trigger distance. Back, the
// obstacle is gone and the robot returns to the start. That return is the
// no-obstacle control, and it also shows the costmaps clearing where the
// obstacle stood.
//
// Every trial can differ. By default the trials are every combination of the
// --start and --goal routes and the --lead, --offset, --trigger, --size and
// --shape values, --repeat times each. --random-goal draws each trial's goal
// from the world's reachable floor, and --random-route its start too, so every
// trial walks a different route; the robot first walks to a start it is not
// at. With --random, each trial draws instead: lead, offset, trigger and size
// uniformly between the smallest and largest value given, route and shape from
// the lists. The obstacle goes in front of the robot unless --at names points,
// where it is dropped once the robot is --lead from them. The pass bar is in
// go2_nav/avoidance.hpp; results go to /home/ws/trials/csv.

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/msg/collision_monitor_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/avoidance.hpp"
#include "go2_nav/command_line.hpp"
#include "go2_nav/navigator.hpp"
#include "go2_nav/spawner.hpp"
#include "go2_nav/trial_files.hpp"
#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
namespace
{
using namespace std::chrono_literals;
using avoidance::Drop;
using avoidance::Sample;
using avoidance::Transition;

// The obstacle goes where the planned path will be, lead metres on, so the
// robot has to be walking towards that point: one still swinging round from
// its last leg, or rounding a bend, would get it off to one side instead.
constexpr double MAX_HEADING_ERROR = 15.0 * M_PI / 180.0;
// How much further than the trigger the robot may drive while lining up. The
// turn at the start of every leg after the first is still settling at 1 m.
constexpr double ALIGN_ALLOWANCE = 1.0;
const char NOT_LINED_UP[] = "never lined up with its path";
constexpr auto SPIN_PERIOD = 20ms;
// --random-goal and --random-route pick among the world's reachable
// spread-out points this far apart, so every leg is long enough to drop
// something into.
constexpr double MIN_GOAL_DISTANCE = 3.0;
// A route given by hand must at least be a route.
constexpr double MIN_ROUTE_LENGTH = 1.0;
// Within this of a trial's start, the robot need not walk there first.
constexpr double AT_START = 0.5;

const std::vector<std::string> METRIC_FIELDS = {
  "trial", "seed", "lead", "offset", "trigger", "start_x", "start_y", "goal_x", "goal_y", "at_x",
  "at_y", "shape",
  "size", "height", "verdict", "failures", "note", "outcome", "recoveries", "got_past",
  "longest_halt", "stop_time", "approach_time", "min_clearance", "onset_clearance",
  "leg_time", "return_outcome", "return_time", "drop_t", "drop_x", "drop_y",
  "drop_heading", "obstacle_x", "obstacle_y"};
const std::vector<std::string> TRAJECTORY_FIELDS = {
  "trial", "leg", "t", "x", "y", "yaw", "speed", "cmd_vx", "cmd_vy", "cmd_wz", "monitor"};

// One ground-truth sample with the command and monitor state at the time.
struct Row
{
  Sample sample;
  std::array<double, 3> command;
  int monitor;
};

// Everything that can differ from one trial to the next.
struct Setup
{
  double lead;
  double offset;
  double trigger;
  Point start;
  Point goal;
  Shape::Kind kind;
  double size;
  std::optional<Point> at;   // drop here instead of in front of the robot
};

// What to drop, and where.
struct Plan
{
  std::string name;
  Setup setup;
  double size;
  double height;
};

// How one leg went, and everything recorded while it ran.
struct Leg
{
  std::string outcome;
  double start{0.0};
  double end{0.0};
  std::optional<Drop> drop;
  std::string note;
  std::vector<Sample> samples;
  std::vector<Transition> transitions;
  std::vector<Row> rows;
  int recoveries{0};
};

// One CSV row: (column, cell) pairs, written in the order of a field list.
using Cells = std::vector<std::pair<std::string, std::string>>;

std::string lookup(const Cells & cells, const std::string & key)
{
  for (const auto & [name, value] : cells) {
    if (name == key) {
      return value;
    }
  }
  return "";
}

std::string optional_cell(const std::optional<double> & value)
{
  return value ? fixed(*value, 3) : "";
}

std::string metres(const std::optional<double> & value)
{
  return value ? fixed(*value, 2) : "-";
}

std::string at(Point p)
{
  return "(" + fixed(p.first, 2) + ", " + fixed(p.second, 2) + ")";
}

std::string shape_name(Shape::Kind kind)
{
  return kind == Shape::Kind::CYLINDER ? "cylinder" : "box";
}

// Quote a CSV cell only when it must be, as Python's csv module does.
std::string csv_cell(const std::string & value)
{
  if (value.find_first_of(",\"\n") == std::string::npos) {
    return value;
  }
  std::string quoted = "\"";
  for (char c : value) {
    quoted += c == '"' ? std::string("\"\"") : std::string(1, c);
  }
  return quoted + "\"";
}

void append_csv(
  const std::string & path, const std::vector<std::string> & fields,
  const std::vector<Cells> & rows)
{
  std::error_code error;
  const bool fresh = !std::filesystem::exists(path, error) ||
    std::filesystem::file_size(path, error) == 0;
  std::ofstream stream(path, std::ios::app);
  auto write = [&](auto value_of) {
      for (std::size_t i = 0; i < fields.size(); ++i) {
        stream << (i ? "," : "") << csv_cell(value_of(fields[i]));
      }
      stream << "\n";
    };
  if (fresh) {
    write([](const std::string & field) {return field;});
  }
  for (const Cells & row : rows) {
    write([&](const std::string & field) {return lookup(row, field);});
  }
}

std::vector<Cells> trajectory(std::size_t index, const std::string & name, const Leg & leg)
{
  std::vector<Cells> rows;
  rows.reserve(leg.rows.size());
  for (const Row & r : leg.rows) {
    rows.push_back(
        {
          {"trial", std::to_string(index)}, {"leg", name}, {"t", fixed(r.sample.t, 3)},
          {"x", fixed(r.sample.x, 3)}, {"y", fixed(r.sample.y, 3)},
          {"yaw", fixed(r.sample.yaw, 3)}, {"speed", fixed(r.sample.speed, 3)},
          {"cmd_vx", fixed(r.command[0], 3)}, {"cmd_vy", fixed(r.command[1], 3)},
          {"cmd_wz", fixed(r.command[2], 3)}, {"monitor", std::to_string(r.monitor)}});
  }
  return rows;
}

// Whether anything about the trials is drawn, so the seed matters.
bool uses_randomness(const CommandLine & cli)
{
  return cli.on("random") || cli.on("random-goal") || cli.on("random-route");
}

using Route = std::pair<Point, Point>;

// Every start paired with every goal at least min_length from it.
std::vector<Route> routes(
  const std::vector<Point> & starts, const std::vector<Point> & goals, double min_length)
{
  std::vector<Route> result;
  for (const Point & start : starts) {
    for (const Point & goal : goals) {
      if (std::hypot(goal.first - start.first, goal.second - start.second) >= min_length) {
        result.emplace_back(start, goal);
      }
    }
  }
  return result;
}
}  // namespace

// A Navigator that also records what the robot and its safety layer did.
class ObstacleTrial : public Navigator
{
public:
  ObstacleTrial(
    const CommandLine & cli, std::optional<World> world, const std::string & world_name,
    std::vector<Setup> setups, unsigned int seed)
  : Navigator("obstacle_trial", sim_time()),
    cli_(cli), world_(std::move(world)), spawner_(world_name), setups_(std::move(setups)),
    seed_(seed),
    csv_(trial_file(cli.has("csv") ? cli.text("csv") : default_trial_name("obstacle_trial")))
  {
    monitor_subscription_ = create_subscription<nav2_msgs::msg::CollisionMonitorState>(
      "collision_monitor_state", 10,
      [this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr msg) {
        if (msg->action_type != monitor_) {
          monitor_ = msg->action_type;
          transitions_.push_back({now_seconds(), monitor_});
        }
      });
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        command_ = {msg->linear.x, msg->linear.y, msg->angular.z};
      });
    plan_subscription_ = create_subscription<nav_msgs::msg::Path>(
      "plan", 10,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        plan_.clear();
        for (const auto & pose : msg->poses) {
          plan_.emplace_back(pose.pose.position.x, pose.pose.position.y);
        }
      });
  }

  // Run every planned trial; return the process exit code.
  int run()
  {
    if (!wait_until_settled()) {
      std::cerr << "obstacle_trial: the robot never settled; is the simulation running?" <<
        std::endl;
      return 1;
    }
    std::cout << "obstacle_trial: " << setups_.size() << " trials, results in " << csv_ <<
      (uses_randomness(cli_) ? ", seed " + std::to_string(seed_) : std::string()) << std::endl;

    std::vector<std::string> verdicts;
    for (std::size_t index = 1; index <= setups_.size() && rclcpp::ok(); ++index) {
      Leg out;
      std::optional<Leg> back;
      const Cells row = trial(index, setups_[index - 1], out, back);
      verdicts.push_back(lookup(row, "verdict"));
      std::cout << summary(row) << std::endl;
      append_csv(csv_, METRIC_FIELDS, {row});
      if (cli_.has("trajectory-csv")) {
        std::vector<Cells> rows = trajectory(index, "out", out);
        if (back) {
          const auto more = trajectory(index, "back", *back);
          rows.insert(rows.end(), more.begin(), more.end());
        }
        append_csv(trial_file(cli_.text("trajectory-csv")), TRAJECTORY_FIELDS, rows);
      }
      if (!back || back->outcome != "reached") {
        std::cerr << "obstacle_trial: the robot did not get to or back to its start, so the "
          "remaining trials would not be comparable. Stopping." << std::endl;
        break;
      }
    }

    const auto passed = std::count(verdicts.begin(), verdicts.end(), "PASS");
    const auto invalid = std::count(verdicts.begin(), verdicts.end(), "INVALID");
    std::cout << "obstacle_trial: " << passed << " of " << verdicts.size() - invalid <<
      " valid trials passed, " << invalid << " invalid, " <<
      setups_.size() - verdicts.size() << " not run" << std::endl;
    return !verdicts.empty() && static_cast<std::size_t>(passed) == setups_.size() ? 0 : 1;
  }

protected:
  void on_odom(const nav_msgs::msg::Odometry & msg) override
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const auto & v = msg.twist.twist.linear;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const Sample sample{now_seconds(), p.x, p.y, yaw, std::hypot(v.x, v.y)};
    samples_.push_back(sample);
    rows_.push_back({sample, command_, monitor_});
  }

private:
  // Stamp everything with simulated time, the clock Nav2 itself runs on.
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

  double covered(Point origin) const
  {
    if (samples_.empty()) {
      return 0.0;
    }
    return std::hypot(samples_.back().x - origin.first, samples_.back().y - origin.second);
  }

  // Whether this is the moment to drop: far enough along the leg, or, for a
  // fixed point, near enough to it.
  bool drop_due(const Plan & plan, Point origin) const
  {
    if (samples_.empty()) {
      return false;
    }
    if (plan.setup.at) {
      const Point & point = *plan.setup.at;
      return std::hypot(samples_.back().x - point.first, samples_.back().y - point.second) <=
             plan.setup.lead + plan.size / 2;
    }
    return covered(origin) >= plan.setup.trigger;
  }

  // Drive to goal and return how it went; with a plan, drop its obstacle.
  Leg leg(Point goal, const Plan * plan)
  {
    samples_.clear();
    transitions_.clear();
    rows_.clear();
    recoveries_ = 0;
    Leg leg;
    leg.start = now_seconds();
    // The monitor only reports changes, so carry its state into the leg.
    transitions_.push_back({leg.start, monitor_});
    const Point origin = position().value_or(Point{0.0, 0.0});
    const GoalHandle::SharedPtr handle = send(
      goal.first, goal.second,
      [this](const Feedback & feedback) {
        recoveries_ = std::max(recoveries_, static_cast<int>(feedback.number_of_recoveries));
      });
    if (!handle) {
      leg.outcome = "rejected";
      leg.end = now_seconds();
      return leg;
    }
    auto result = client_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(cli_.number("timeout"));
    while (leg.outcome.empty()) {
      spin_once(SPIN_PERIOD);
      const bool due = plan != nullptr && !leg.drop && leg.note.empty() && drop_due(*plan, origin);
      if (!rclcpp::ok()) {
        leg.outcome = "interrupted";
      } else if (result.wait_for(0s) == std::future_status::ready) {
        leg.outcome = outcome(result.get());
      } else if (upright() == false) {
        leg.outcome = "fell";
      } else if (std::chrono::steady_clock::now() > deadline) {
        leg.outcome = "timeout";
      } else if (due) {
        std::tie(leg.drop, leg.note) = drop_obstacle(*plan, goal);
        // Still swinging round from the last leg: wait for it to line up, but
        // only for so long, or the drop would land near the goal.
        if (leg.note.rfind(NOT_LINED_UP, 0) == 0 &&
          covered(origin) < plan->setup.trigger + ALIGN_ALLOWANCE)
        {
          leg.note.clear();
        }
      }
    }
    if (plan != nullptr && plan->setup.at && !leg.drop && leg.note.empty()) {
      leg.note = "the robot never came within " + fixed(plan->setup.lead, 1) + " m of " +
        at(*plan->setup.at);
    }
    if (result.wait_for(0s) != std::future_status::ready) {
      cancel(handle);
    }
    leg.end = now_seconds();
    leg.samples = samples_;
    leg.transitions = transitions_;
    leg.rows = rows_;
    leg.recoveries = recoveries_;
    return leg;
  }

  std::pair<std::optional<Drop>, std::string> drop_obstacle(const Plan & plan, Point goal)
  {
    const Sample here = samples_.back();
    std::optional<double> heading = avoidance::travel_heading(samples_);
    double x = 0.0;
    double y = 0.0;
    if (plan.setup.at) {
      // A chosen point: the robot need not be heading at it, but the line it
      // was driving along still defines what counts as dodging.
      std::tie(x, y) = *plan.setup.at;
      if (!heading) {
        heading = std::atan2(y - here.y, x - here.x);
      }
    } else {
      if (!heading) {
        return {std::nullopt, std::string(NOT_LINED_UP) + ": not moving"};
      }
      // Towards the path lead metres on, or the goal before Nav2 has planned.
      const Point target = avoidance::ahead_on_path(
        plan_, here.x, here.y, plan.setup.lead + plan.size / 2).value_or(goal);
      const double bearing = std::atan2(target.second - here.y, target.first - here.x);
      const double error = std::abs(avoidance::wrap(*heading - bearing));
      if (error > MAX_HEADING_ERROR) {
        return {std::nullopt, std::string(NOT_LINED_UP) + ": heading " +
          fixed(error * 180.0 / M_PI, 0) + " deg off it"};
      }
      std::tie(x, y) = avoidance::drop_point(
        here.x, here.y, *heading, plan.setup.lead, plan.setup.offset, plan.size);
    }
    const Shape shape = plan.setup.kind == Shape::Kind::CYLINDER ?
      Shape::cylinder(plan.name, x, y, plan.size / 2) :
      Shape::box(plan.name, x, y, plan.size, plan.size, *heading);
    if (world_) {
      const std::string blocker = avoidance::drop_blocker(
        shape, *world_, {{here.x, here.y}}, {}, avoidance::KEEP_AWAY);
      if (!blocker.empty()) {
        return {std::nullopt, "no drop at " + at({x, y}) + ": " + blocker};
      }
    }
    if (!spawner_.spawn(shape, plan.height)) {
      return {std::nullopt, "Gazebo refused the obstacle"};
    }
    return {Drop{now_seconds(), here.x, here.y, *heading, shape}, ""};
  }

  // Run one outbound leg with an obstacle and the return; return its CSV row.
  Cells trial(std::size_t index, const Setup & setup, Leg & out, std::optional<Leg> & back)
  {
    const Plan plan{
      "dynamic_obstacle_" + std::to_string(::getpid()) + "_" + std::to_string(index),
      setup, setup.size, cli_.number("height")};
    const auto here = position();
    std::string positioning;
    if (!here ||
      std::hypot(here->first - setup.start.first, here->second - setup.start.second) > AT_START)
    {
      positioning = leg(setup.start, nullptr).outcome;
    }
    if (!positioning.empty() && positioning != "reached") {
      out.outcome = "not run";
      out.note = "could not walk to the start " + at(setup.start) + ": " + positioning;
    } else {
      out = leg(setup.goal, &plan);
      if (out.drop) {
        spawner_.remove(plan.name);
      }
      if (out.outcome != "fell" && out.outcome != "interrupted") {
        back = leg(setup.start, nullptr);
      }
    }

    Cells row = {
      {"trial", std::to_string(index)},
      {"seed", uses_randomness(cli_) ? std::to_string(seed_) : ""},
      {"lead", fixed(setup.lead, 3)}, {"offset", fixed(setup.offset, 3)},
      {"trigger", fixed(setup.trigger, 3)},
      {"start_x", fixed(setup.start.first, 3)}, {"start_y", fixed(setup.start.second, 3)},
      {"goal_x", fixed(setup.goal.first, 3)}, {"goal_y", fixed(setup.goal.second, 3)},
      {"at_x", setup.at ? fixed(setup.at->first, 3) : ""},
      {"at_y", setup.at ? fixed(setup.at->second, 3) : ""},
      {"shape", shape_name(setup.kind)},
      {"size", fixed(plan.size, 3)}, {"height", fixed(plan.height, 3)},
      {"outcome", out.outcome}, {"leg_time", fixed(out.end - out.start, 3)},
      {"return_outcome", back ? back->outcome : ""},
      {"return_time", back ? fixed(back->end - back->start, 3) : ""}};
    if (!out.drop) {
      row.push_back({"verdict", "INVALID"});
      row.push_back({"note", out.note.empty() ? "the obstacle was never dropped" : out.note});
      return row;
    }
    const Drop & drop = *out.drop;
    const avoidance::Metrics metrics = avoidance::score(
      out.samples, out.transitions, drop, out.end, out.outcome, out.recoveries);
    std::string reasons;
    for (const std::string & reason : avoidance::failures(metrics)) {
      reasons += (reasons.empty() ? "" : "; ") + reason;
    }
    row.insert(
      row.end(), {
        {"verdict", reasons.empty() ? "PASS" : "FAIL"}, {"failures", reasons},
        {"recoveries", std::to_string(metrics.recoveries)},
        {"got_past", metrics.got_past ? "true" : "false"},
        {"longest_halt", fixed(metrics.longest_halt, 3)},
        {"stop_time", fixed(metrics.stop_time, 3)},
        {"approach_time", fixed(metrics.approach_time, 3)},
        {"min_clearance", optional_cell(metrics.min_clearance)},
        {"onset_clearance", optional_cell(metrics.onset_clearance)},
        {"drop_t", fixed(drop.t - out.start, 3)}, {"drop_x", fixed(drop.x, 3)},
        {"drop_y", fixed(drop.y, 3)}, {"drop_heading", fixed(drop.heading, 3)},
        {"obstacle_x", fixed(drop.shape.x, 3)}, {"obstacle_y", fixed(drop.shape.y, 3)}});
    metrics_[index] = metrics;
    return row;
  }

  // The one line printed for a finished trial.
  std::string summary(const Cells & row) const
  {
    const std::size_t index = std::stoul(lookup(row, "trial"));
    const Setup & setup = setups_.at(index - 1);
    std::string head = "trial " + lookup(row, "trial") + ": " + shape_name(setup.kind) +
      ", " + at(setup.start) + " to " + at(setup.goal) + ", ";
    if (setup.at) {
      head += "at " + at(*setup.at) + " within " + fixed(setup.lead, 1) + " m";
    } else {
      head += "lead " + fixed(setup.lead, 1) + " m, offset " +
        (setup.offset < 0 ? "" : "+") + fixed(setup.offset, 2) + " m, trigger " +
        fixed(setup.trigger, 1) + " m";
    }
    if (lookup(row, "verdict") == "INVALID") {
      return head + ": INVALID, " + lookup(row, "note");
    }
    const avoidance::Metrics & m = metrics_.at(index);
    const std::string verdict = lookup(row, "verdict") == "PASS" ? "PASS" :
      "FAIL (" + lookup(row, "failures") + ")";
    return head + ": " + verdict + ". Clearance " + metres(m.min_clearance) + " m, dodged " +
           metres(m.onset_clearance) + " m out, longest stop " + fixed(m.longest_halt, 1) +
           " s, approach " + fixed(m.approach_time, 1) + " s, " +
           std::to_string(m.recoveries) + " recoveries, " +
           fixed(std::stod(lookup(row, "leg_time")), 0) + " s";
  }

  const CommandLine & cli_;
  std::optional<World> world_;
  Spawner spawner_;
  std::vector<Setup> setups_;
  unsigned int seed_;
  std::string csv_;

  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr monitor_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  std::vector<Point> plan_;

  std::vector<Sample> samples_;
  std::vector<Transition> transitions_;
  std::vector<Row> rows_;
  std::array<double, 3> command_{0.0, 0.0, 0.0};
  int monitor_{avoidance::DO_NOTHING};
  int recoveries_{0};
  std::map<std::size_t, avoidance::Metrics> metrics_;
};

namespace
{
std::vector<Shape::Kind> kinds(const CommandLine & cli)
{
  std::vector<Shape::Kind> result;
  for (const std::string & shape : cli.texts("shape")) {
    result.push_back(shape == "cylinder" ? Shape::Kind::CYLINDER : Shape::Kind::BOX);
  }
  return result;
}

// Every combination of the routes and lists given, --repeat times each.
std::vector<Setup> every_combination(const CommandLine & cli, const std::vector<Route> & given)
{
  std::vector<std::optional<Point>> points;
  for (const Point & p : cli.points("at")) {
    points.emplace_back(p);
  }
  if (points.empty()) {
    points.emplace_back(std::nullopt);
  }
  // A fixed point makes the offset and trigger meaningless; do not repeat
  // trials over them.
  const std::vector<double> offsets = cli.has("at") ? std::vector<double>{0.0} :
  cli.numbers("offset");
  const std::vector<double> triggers = cli.has("at") ? std::vector<double>{0.0} :
  cli.numbers("trigger");
  std::vector<Setup> setups;
  for (const auto & point : points) {
    for (const auto & [start, goal] : given) {
      for (const Shape::Kind kind : kinds(cli)) {
        for (double size : cli.numbers("size")) {
          for (double lead : cli.numbers("lead")) {
            for (double offset : offsets) {
              for (double trigger : triggers) {
                for (int i = 0; i < cli.integer("repeat"); ++i) {
                  setups.push_back({lead, offset, trigger, start, goal, kind, size, point});
                }
              }
            }
          }
        }
      }
    }
  }
  return setups;
}

// --repeat trials, each drawn at random from what was given.
std::vector<Setup> random_draws(
  const CommandLine & cli, const std::vector<Route> & given, std::mt19937 & generator)
{
  auto pick = [&](const auto & values) {
      return values[std::uniform_int_distribution<std::size_t>(0, values.size() - 1)(generator)];
    };
  const auto shape_kinds = kinds(cli);
  const auto points = cli.points("at");
  std::vector<Setup> setups;
  for (int i = 0; i < cli.integer("repeat"); ++i) {
    const Route route = pick(given);
    Setup setup{
      avoidance::draw_between(cli.numbers("lead"), generator),
      avoidance::draw_between(cli.numbers("offset"), generator),
      avoidance::draw_between(cli.numbers("trigger"), generator), route.first, route.second,
      pick(shape_kinds), avoidance::draw_between(cli.numbers("size"), generator), std::nullopt};
    if (!points.empty()) {
      setup.at = pick(points);
    }
    setups.push_back(setup);
  }
  return setups;
}

// Check what the flags cannot express on their own; print the first problem.
bool sensible(const CommandLine & cli)
{
  const auto sizes = cli.numbers("size");
  const bool positive = *std::min_element(sizes.begin(), sizes.end()) > 0 &&
    cli.number("height") > 0 && cli.number("timeout") > 0;
  const auto triggers = cli.numbers("trigger");
  const auto leads = cli.numbers("lead");
  const auto shapes = cli.texts("shape");
  const bool shapes_known = std::all_of(
    shapes.begin(), shapes.end(),
    [](const std::string & s) {return s == "box" || s == "cylinder";});
  std::string problem;
  if (cli.integer("repeat") < 1) {
    problem = "--repeat must be at least 1";
  } else if (!shapes_known) {
    problem = "--shape takes box or cylinder";
  } else if (!positive) {
    problem = "--size, --height and --timeout must be positive";
  } else if (*std::min_element(leads.begin(), leads.end()) < avoidance::KEEP_AWAY) {
    problem = "--lead must be at least " + fixed(avoidance::KEEP_AWAY, 1) +
      " m, or the obstacle lands on the robot";
  } else if (*std::min_element(triggers.begin(), triggers.end()) < 0) {
    problem = "--trigger cannot be negative";
  } else if ((cli.on("random-goal") || cli.on("random-route")) && !cli.has("world")) {
    problem = "--random-goal and --random-route need --world, to know which points are "
      "reachable";
  }
  if (!problem.empty()) {
    std::cerr << "obstacle_trial: error: " << problem << std::endl;
  }
  return problem.empty();
}

int run(const CommandLine & cli)
{
  if (!sensible(cli)) {
    return 2;
  }
  std::optional<World> world;
  std::string world_name = cli.text("world-name");
  if (cli.has("world")) {
    try {
      world = read_world(cli.text("world"));
      world_name = world->name;
    } catch (const std::exception & error) {
      std::cerr << "obstacle_trial: cannot read the world " << cli.text("world") << ": " <<
        error.what() << std::endl;
      return 1;
    }
  }

  std::vector<Point> starts = cli.points("start");
  std::vector<Point> goals = cli.points("goal");
  double min_length = MIN_ROUTE_LENGTH;
  if (world) {
    Floor floor(*world);
    // Reachability is measured from the first start, the spawn by default.
    const Point from = starts.front();
    if (cli.on("random-goal") || cli.on("random-route")) {
      const auto spread = floor.waypoints(from);
      if (cli.on("random-route")) {
        starts = spread;
      }
      goals = spread;
      min_length = MIN_GOAL_DISTANCE;
    }
    // A random world can put a default point inside a wall; say so up front.
    std::vector<Point> points = starts;
    points.insert(points.end(), goals.begin(), goals.end());
    for (const Point & point : points) {
      const auto [ok, reason] = floor.status(point.first, point.second, from);
      if (!ok) {
        std::cerr << "obstacle_trial: " << reason << ". Pick another with --start or --goal, "
          "or let --random-goal or --random-route choose." << std::endl;
        return 1;
      }
    }
  }
  const std::vector<Route> given = routes(starts, goals, min_length);
  if (given.empty()) {
    std::cerr << "obstacle_trial: no start and goal are " << fixed(min_length, 1) <<
      " m apart or more" << std::endl;
    return 1;
  }

  const unsigned int seed = cli.has("seed") ? static_cast<unsigned int>(cli.integer("seed")) :
    std::random_device{}();
  std::mt19937 generator(seed);
  // Drawn goals or routes: every trial gets its own, whichever mode built it,
  // so the combinations are of everything else.
  const bool drawn_routes = cli.on("random-goal") || cli.on("random-route");
  std::vector<Setup> setups = cli.on("random") ? random_draws(cli, given, generator) :
    every_combination(cli, drawn_routes ? std::vector<Route>{given.front()} : given);
  if (drawn_routes) {
    for (Setup & setup : setups) {
      const Route & route =
        given[std::uniform_int_distribution<std::size_t>(0, given.size() - 1)(generator)];
      setup.start = route.first;
      setup.goal = route.second;
    }
  }
  try {
    return std::make_shared<ObstacleTrial>(cli, std::move(world), world_name, std::move(setups),
             seed)->run();
  } catch (const std::filesystem::filesystem_error & error) {
    std::cerr << "obstacle_trial: cannot write the results: " << error.what() << std::endl;
    return 1;
  }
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
    std::cerr << "obstacle_trial: error: " << error.what() << std::endl;
    return 2;
  }
  CommandLine cli(
    "obstacle_trial",
    "Drive at a goal, drop an obstacle in the robot's path, and score the dodge.");
  cli.add(
    "start", CommandLine::Kind::POINT,
    "where trials start and return to, in the map frame; every one paired with every --goal "
    "is a route. The robot walks to a trial's start first. Defaults to the spawn.",
    {"0,0"}, true);
  cli.add(
    "goal", CommandLine::Kind::POINT,
    "the outbound goals. The default crosses the open middle of arena.sdf.", {"5,0"}, true);
  cli.add(
    "random-goal", CommandLine::Kind::SWITCH,
    "give every trial its own goal, drawn from the reachable floor of --world at least 3 m "
    "from its start");
  cli.add(
    "random-route", CommandLine::Kind::SWITCH,
    "give every trial its own start and goal, both drawn from the reachable floor of --world "
    "at least 3 m apart, so every trial walks a different route");
  cli.add(
    "lead", CommandLine::Kind::NUMBER,
    "metres from the robot centre to the obstacle's near face when it appears, at least 0.9; "
    "with --at, how close the robot comes to the point before it appears", {"1.5"}, true);
  cli.add(
    "offset", CommandLine::Kind::NUMBER,
    "sideways shift of the obstacle, positive to the robot's left", {"0.0"}, true);
  cli.add(
    "trigger", CommandLine::Kind::NUMBER, "metres driven before the obstacle appears", {"1.0"},
    true);
  cli.add(
    "at", CommandLine::Kind::POINT,
    "drop at these world points instead of in front of the robot, one per trial", {}, true);
  cli.add(
    "shape", CommandLine::Kind::TEXT, "box, cylinder, or both", {"box"}, true);
  cli.add(
    "size", CommandLine::Kind::NUMBER, "box side or cylinder diameter", {"0.5"}, true);
  cli.add(
    "height", CommandLine::Kind::NUMBER,
    "obstacle height. The scan only sees what reaches above 0.30 m", {"1.0"});
  cli.add(
    "repeat", CommandLine::Kind::INTEGER,
    "runs of every combination; with --random, the number of trials", {"1"});
  cli.add(
    "random", CommandLine::Kind::SWITCH,
    "draw each trial instead: lead, offset, trigger and size between the smallest and "
    "largest value given, route and shape from the lists");
  cli.add(
    "seed", CommandLine::Kind::INTEGER,
    "seed for --random, --random-goal and --random-route, to replay a run; printed at the "
    "start when not given");
  cli.add(
    "world", CommandLine::Kind::TEXT,
    "the .sdf running in Gazebo. Gives the world name, checks the goals are reachable, and "
    "drops only where the random world generator could have put an obstacle: off walls, "
    "1.2 m from other obstacles, 0.9 m from the robot, sealing no passage.");
  cli.add(
    "world-name", CommandLine::Kind::TEXT, "Gazebo world name, when --world is not given",
    {"arena"});
  cli.add("timeout", CommandLine::Kind::NUMBER, "seconds allowed per leg", {"180"});
  cli.add(
    "csv", CommandLine::Kind::TEXT,
    "results file; a relative one goes in " + std::string(go2_nav::CSV_DIR) +
    ". Default: obstacle_trial_<time>.csv there");
  cli.add(
    "trajectory-csv", CommandLine::Kind::TEXT,
    "also keep every ground-truth sample, in this file, relative ones in " +
    std::string(go2_nav::CSV_DIR));

  const int code = cli.parse({args.begin() + 1, args.end()}) ?
    go2_nav::run(cli) : cli.exit_code();
  rclcpp::shutdown();
  return code;
}

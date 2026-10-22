// Copyright 2026 INF3995-102
//
// Drive at a goal, drop an obstacle in the robot's path, and score the dodge.
//
//   ros2 run go2_nav obstacle_trial --world W --lead 1.0 1.5 2.0 \
//     --offset 0.0 0.15 --repeat 2 --csv trials.csv
//
// Simulation only: the obstacle is spawned through Gazebo and the dodge is
// scored against ground truth. Every trial is two legs. Outbound, the robot
// drives from --start to --goal, and the obstacle appears in front of it once
// it has covered --trigger metres. Back, the obstacle is gone and the robot
// returns to the start. That return is the no-obstacle control, and it also
// shows the costmaps clearing where the obstacle stood.
//
// Several --lead and --offset values run every combination, --repeat times
// each. The pass bar is in go2_nav/avoidance.hpp.

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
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
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <gz/transport/Node.hh>
#include <nav2_msgs/msg/collision_monitor_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/avoidance.hpp"
#include "go2_nav/command_line.hpp"
#include "go2_nav/navigator.hpp"
#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
namespace
{
using namespace std::chrono_literals;
using avoidance::Drop;
using avoidance::Sample;
using avoidance::Transition;

// The obstacle goes in front of the direction of travel, so a robot still
// swinging round from its last leg would get it off to one side instead.
constexpr double MAX_HEADING_ERROR = 15.0 * M_PI / 180.0;
// How much further than --trigger the robot may drive while lining up. The
// turn at the start of every leg after the first is still settling at 1 m.
constexpr double ALIGN_ALLOWANCE = 1.0;
const char NOT_LINED_UP[] = "never lined up with the goal";
constexpr unsigned int GZ_TIMEOUT_MS = 2000;
constexpr auto SPIN_PERIOD = 20ms;

const std::vector<std::string> METRIC_FIELDS = {
  "trial", "lead", "offset", "shape", "size", "height", "verdict", "failures",
  "note", "outcome", "recoveries", "got_past", "longest_halt", "stop_time",
  "approach_time", "min_clearance", "onset_clearance", "leg_time",
  "return_outcome", "return_time", "drop_t", "drop_x", "drop_y",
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

// What to drop, and where.
struct Plan
{
  std::string name;
  double lead;
  double offset;
  double trigger;
  Shape::Kind kind;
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
}  // namespace

// Create and remove obstacles in a running Gazebo world.
class Spawner
{
public:
  explicit Spawner(std::string world)
  : world_(std::move(world)) {}

  // Create a static obstacle with shape's footprint; report success.
  bool spawn(const Shape & shape, double height)
  {
    gz::msgs::EntityFactory request;
    request.set_sdf(avoidance::obstacle_sdf(shape, height));
    request.set_name(shape.name);
    request.set_allow_renaming(false);
    request.mutable_pose()->mutable_position()->set_x(shape.x);
    request.mutable_pose()->mutable_position()->set_y(shape.y);
    request.mutable_pose()->mutable_position()->set_z(height / 2);
    request.mutable_pose()->mutable_orientation()->set_z(std::sin(shape.yaw / 2));
    request.mutable_pose()->mutable_orientation()->set_w(std::cos(shape.yaw / 2));
    gz::msgs::Boolean reply;
    bool result = false;
    return node_.Request("/world/" + world_ + "/create", request, GZ_TIMEOUT_MS, reply, result) &&
           result && reply.data();
  }

  // Delete the named model; report success.
  bool remove(const std::string & name)
  {
    gz::msgs::Entity request;
    request.set_name(name);
    request.set_type(gz::msgs::Entity::MODEL);
    gz::msgs::Boolean reply;
    bool result = false;
    return node_.Request("/world/" + world_ + "/remove", request, GZ_TIMEOUT_MS, reply, result) &&
           result && reply.data();
  }

private:
  gz::transport::Node node_;
  std::string world_;
};

// A Navigator that also records what the robot and its safety layer did.
class ObstacleTrial : public Navigator
{
public:
  ObstacleTrial(const CommandLine & cli, std::vector<Shape> walls, const std::string & world)
  : Navigator("obstacle_trial", sim_time()),
    cli_(cli), walls_(std::move(walls)), spawner_(world)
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
  }

  // Run every requested trial; return the process exit code.
  int run()
  {
    std::vector<std::pair<double, double>> combinations;
    for (double lead : cli_.numbers("lead")) {
      for (double offset : cli_.numbers("offset")) {
        for (int i = 0; i < cli_.integer("repeat"); ++i) {
          combinations.emplace_back(lead, offset);
        }
      }
    }
    if (!wait_until_settled()) {
      std::cerr << "obstacle_trial: the robot never settled; is the simulation running?" <<
        std::endl;
      return 1;
    }

    std::vector<std::string> verdicts;
    for (std::size_t index = 1; index <= combinations.size() && rclcpp::ok(); ++index) {
      const auto [lead, offset] = combinations[index - 1];
      Leg out;
      std::optional<Leg> back;
      const Cells row = trial(index, lead, offset, out, back);
      verdicts.push_back(lookup(row, "verdict"));
      std::cout << summary(row) << std::endl;
      if (cli_.has("csv")) {
        append_csv(cli_.text("csv"), METRIC_FIELDS, {row});
      }
      if (cli_.has("trajectory-csv")) {
        std::vector<Cells> rows = trajectory(index, "out", out);
        if (back) {
          const auto more = trajectory(index, "back", *back);
          rows.insert(rows.end(), more.begin(), more.end());
        }
        append_csv(cli_.text("trajectory-csv"), TRAJECTORY_FIELDS, rows);
      }
      if (!back || back->outcome != "reached") {
        std::cerr << "obstacle_trial: the robot did not get back to the start, so the "
          "remaining trials would not be comparable. Stopping." << std::endl;
        break;
      }
    }

    const auto passed = std::count(verdicts.begin(), verdicts.end(), "PASS");
    const auto invalid = std::count(verdicts.begin(), verdicts.end(), "INVALID");
    std::cout << "obstacle_trial: " << passed << " of " << verdicts.size() - invalid <<
      " valid trials passed, " << invalid << " invalid, " <<
      combinations.size() - verdicts.size() << " not run" << std::endl;
    return !verdicts.empty() && static_cast<std::size_t>(passed) == combinations.size() ? 0 : 1;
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
      const bool drop_due = plan != nullptr && !leg.drop && leg.note.empty() &&
        covered(origin) >= plan->trigger;
      if (!rclcpp::ok()) {
        leg.outcome = "interrupted";
      } else if (result.wait_for(0s) == std::future_status::ready) {
        leg.outcome = outcome(result.get());
      } else if (upright() == false) {
        leg.outcome = "fell";
      } else if (std::chrono::steady_clock::now() > deadline) {
        leg.outcome = "timeout";
      } else if (drop_due) {
        std::tie(leg.drop, leg.note) = drop_obstacle(*plan, goal);
        // Still swinging round from the last leg: wait for it to line up, but
        // only for so long, or the drop would land near the goal.
        if (leg.note.rfind(NOT_LINED_UP, 0) == 0 &&
          covered(origin) < plan->trigger + ALIGN_ALLOWANCE)
        {
          leg.note.clear();
        }
      }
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
    const std::optional<double> heading = avoidance::travel_heading(samples_);
    if (!heading) {
      return {std::nullopt, std::string(NOT_LINED_UP) + ": not moving"};
    }
    const double bearing = std::atan2(goal.second - here.y, goal.first - here.x);
    const double error = std::abs(avoidance::wrap(*heading - bearing));
    if (error > MAX_HEADING_ERROR) {
      return {std::nullopt, std::string(NOT_LINED_UP) + ": heading " +
        fixed(error * 180.0 / M_PI, 0) + " deg off the goal"};
    }
    const auto [x, y] = avoidance::drop_point(
      here.x, here.y, *heading, plan.lead, plan.offset, plan.size);
    const Shape shape = plan.kind == Shape::Kind::CYLINDER ?
      Shape::cylinder(plan.name, x, y, plan.size / 2) :
      Shape::box(plan.name, x, y, plan.size, plan.size, *heading);
    for (const Shape & wall : walls_) {
      if (wall.hits(x, y, plan.size)) {
        return {std::nullopt, "the drop point is against one of the world's obstacles"};
      }
    }
    if (!spawner_.spawn(shape, plan.height)) {
      return {std::nullopt, "Gazebo refused the obstacle"};
    }
    return {Drop{now_seconds(), here.x, here.y, *heading, shape}, ""};
  }

  // Run one outbound leg with an obstacle and the return; return its CSV row.
  Cells trial(
    std::size_t index, double lead, double offset, Leg & out, std::optional<Leg> & back)
  {
    const Plan plan{
      "dynamic_obstacle_" + std::to_string(::getpid()) + "_" + std::to_string(index),
      lead, offset, cli_.number("trigger"),
      cli_.text("shape") == "cylinder" ? Shape::Kind::CYLINDER : Shape::Kind::BOX,
      cli_.number("size"), cli_.number("height")};
    out = leg(cli_.point("goal"), &plan);
    if (out.drop) {
      spawner_.remove(plan.name);
    }
    if (out.outcome != "fell" && out.outcome != "interrupted") {
      back = leg(cli_.point("start"), nullptr);
    }

    Cells row = {
      {"trial", std::to_string(index)}, {"lead", fixed(lead, 3)},
      {"offset", fixed(offset, 3)}, {"shape", cli_.text("shape")},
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
    const std::string offset = lookup(row, "offset");
    const std::string head = "trial " + lookup(row, "trial") + ": lead " +
      fixed(std::stod(lookup(row, "lead")), 1) + " m, offset " +
      (offset[0] == '-' ? "" : "+") + fixed(std::stod(offset), 2) + " m";
    if (lookup(row, "verdict") == "INVALID") {
      return head + ": INVALID, " + lookup(row, "note");
    }
    const avoidance::Metrics & m = metrics_.at(std::stoul(lookup(row, "trial")));
    const std::string verdict = lookup(row, "verdict") == "PASS" ? "PASS" :
      "FAIL (" + lookup(row, "failures") + ")";
    return head + ": " + verdict + ". Clearance " + metres(m.min_clearance) + " m, dodged " +
           metres(m.onset_clearance) + " m out, longest stop " + fixed(m.longest_halt, 1) +
           " s, approach " + fixed(m.approach_time, 1) + " s, " +
           std::to_string(m.recoveries) + " recoveries, " +
           fixed(std::stod(lookup(row, "leg_time")), 0) + " s";
  }

  const CommandLine & cli_;
  std::vector<Shape> walls_;
  Spawner spawner_;

  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr monitor_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;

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
// Check what the flags cannot express on their own; print the first problem.
bool sensible(const CommandLine & cli)
{
  const bool positive =
    cli.number("size") > 0 && cli.number("height") > 0 && cli.number("timeout") > 0;
  std::string problem;
  if (cli.integer("repeat") < 1) {
    problem = "--repeat must be at least 1";
  } else if (cli.text("shape") != "box" && cli.text("shape") != "cylinder") {
    problem = "--shape must be box or cylinder";
  } else if (!positive) {
    problem = "--size, --height and --timeout must be positive";
  } else if (cli.number("trigger") < 0) {
    problem = "--trigger cannot be negative";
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
  std::vector<Shape> walls;
  std::string world_name = cli.text("world-name");
  if (cli.has("world")) {
    try {
      World world = read_world(cli.text("world"));
      walls = std::move(world.shapes);
      world_name = world.name;
    } catch (const std::exception & error) {
      std::cerr << "obstacle_trial: cannot read the world " << cli.text("world") << ": " <<
        error.what() << std::endl;
      return 1;
    }
  }
  return std::make_shared<ObstacleTrial>(cli, std::move(walls), world_name)->run();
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
    "where every trial starts and returns to, in the map frame. Defaults to the spawn.",
    {"0,0"});
  cli.add(
    "goal", CommandLine::Kind::POINT,
    "the outbound goal. The default crosses the open middle of arena.sdf.", {"5,0"});
  cli.add(
    "lead", CommandLine::Kind::NUMBER,
    "metres from the robot centre to the obstacle's near face when it appears", {"1.5"}, true);
  cli.add(
    "offset", CommandLine::Kind::NUMBER,
    "sideways shift of the obstacle, positive to the robot's left", {"0.0"}, true);
  cli.add(
    "repeat", CommandLine::Kind::INTEGER, "runs of every lead and offset combination", {"1"});
  cli.add(
    "trigger", CommandLine::Kind::NUMBER, "metres driven before the obstacle appears", {"1.0"});
  cli.add("shape", CommandLine::Kind::TEXT, "box or cylinder", {"box"});
  cli.add("size", CommandLine::Kind::NUMBER, "box side or cylinder diameter", {"0.5"});
  cli.add(
    "height", CommandLine::Kind::NUMBER,
    "obstacle height. The scan only sees what reaches above 0.30 m", {"1.0"});
  cli.add(
    "world", CommandLine::Kind::TEXT,
    "the .sdf running in Gazebo. Gives the world name and keeps obstacles off its walls.");
  cli.add(
    "world-name", CommandLine::Kind::TEXT, "Gazebo world name, when --world is not given",
    {"arena"});
  cli.add("timeout", CommandLine::Kind::NUMBER, "seconds allowed per leg", {"180"});
  cli.add("csv", CommandLine::Kind::TEXT, "append one row of metrics per trial here");
  cli.add(
    "trajectory-csv", CommandLine::Kind::TEXT, "append every ground-truth sample here");

  const int code = cli.parse({args.begin() + 1, args.end()}) ?
    go2_nav::run(cli) : cli.exit_code();
  rclcpp::shutdown();
  return code;
}

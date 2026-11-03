// Copyright 2026 INF3995-102
//
// The flags of go2_sim_tools' hand-run tools: go_to, map_world and obstacle_trial.
//
// They are run from a terminal, so they take --name value flags the way their
// Python predecessors did, rather than ROS parameters. ROS's own arguments
// (--ros-args ...) are stripped by rclcpp before these are parsed.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "go2_sim_tools/world_geometry.hpp"

namespace go2_sim_tools
{
class CommandLine
{
public:
  enum class Kind { TEXT, NUMBER, INTEGER, POINT, SWITCH };

  CommandLine(std::string program, std::string summary);

  void add(
    const std::string & name, Kind kind, const std::string & help,
    std::vector<std::string> fallback = {}, bool many = false);

  bool parse(const std::vector<std::string> & args);
  int exit_code() const {return exit_code_;}

  bool has(const std::string & name) const;
  bool on(const std::string & name) const;
  std::string text(const std::string & name) const;
  double number(const std::string & name) const;
  int integer(const std::string & name) const;
  Point point(const std::string & name) const;
  std::vector<double> numbers(const std::string & name) const;
  std::vector<std::string> texts(const std::string & name) const;
  std::vector<Point> points(const std::string & name) const;

  std::string help() const;

  static std::optional<Point> parse_point(const std::string & text);

private:
  struct Option
  {
    Kind kind;
    std::string help;
    std::vector<std::string> fallback;
    bool many;
  };

  bool fail(const std::string & message);
  bool valid(const Option & option, const std::string & value) const;
  const std::vector<std::string> & values(const std::string & name) const;

  std::string program_;
  std::string summary_;
  std::vector<std::pair<std::string, Option>> options_;
  std::map<std::string, std::vector<std::string>> given_;
  int exit_code_{0};
};
}  // namespace go2_sim_tools

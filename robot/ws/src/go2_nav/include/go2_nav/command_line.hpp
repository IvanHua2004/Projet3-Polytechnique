// Copyright 2026 INF3995-102
//
// The flags of go2_nav's hand-run tools: go_to, map_world and obstacle_trial.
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

#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
class CommandLine
{
public:
  enum class Kind { TEXT, NUMBER, INTEGER, POINT, SWITCH };

  CommandLine(std::string program, std::string summary);

  // Declare --name. A switch takes no value; many lets it take several, as
  // in --lead 1.0 1.5. fallback is the value when the flag is not given.
  void add(
    const std::string & name, Kind kind, const std::string & help,
    std::vector<std::string> fallback = {}, bool many = false);

  // Parse the program's arguments, without argv[0]. Returns false after
  // printing either the help (exit_code 0) or what was wrong (exit_code 2).
  bool parse(const std::vector<std::string> & args);
  int exit_code() const {return exit_code_;}

  // Whether the flag was given, or has a fallback.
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

  // An "X,Y" pair, or nothing when text is not two numbers.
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
}  // namespace go2_nav

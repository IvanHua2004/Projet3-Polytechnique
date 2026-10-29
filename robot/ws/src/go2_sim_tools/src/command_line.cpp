// Copyright 2026 INF3995-102
#include "go2_sim_tools/command_line.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace go2_sim_tools
{
namespace
{
std::optional<double> to_number(const std::string & text)
{
  try {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used == text.size() && std::isfinite(value)) {
      return value;
    }
  } catch (const std::exception &) {
  }
  return std::nullopt;
}

std::string metavar(CommandLine::Kind kind)
{
  switch (kind) {
    case CommandLine::Kind::NUMBER: return " NUMBER";
    case CommandLine::Kind::INTEGER: return " N";
    case CommandLine::Kind::POINT: return " X,Y";
    case CommandLine::Kind::TEXT: return " TEXT";
    case CommandLine::Kind::SWITCH: return "";
  }
  return "";
}
}  // namespace

CommandLine::CommandLine(std::string program, std::string summary)
: program_(std::move(program)), summary_(std::move(summary))
{
}

void CommandLine::add(
  const std::string & name, Kind kind, const std::string & help,
  std::vector<std::string> fallback, bool many)
{
  options_.push_back({name, Option{kind, help, std::move(fallback), many}});
}

std::optional<Point> CommandLine::parse_point(const std::string & text)
{
  const auto comma = text.find(',');
  if (comma == std::string::npos) {
    return std::nullopt;
  }
  const auto x = to_number(text.substr(0, comma));
  const auto y = to_number(text.substr(comma + 1));
  if (!x || !y) {
    return std::nullopt;
  }
  return Point{*x, *y};
}

bool CommandLine::valid(const Option & option, const std::string & value) const
{
  switch (option.kind) {
    case Kind::NUMBER:
      return to_number(value).has_value();
    case Kind::INTEGER: {
        const auto number = to_number(value);
        return number && std::floor(*number) == *number;
      }
    case Kind::POINT:
      return parse_point(value).has_value();
    default:
      return true;
  }
}

bool CommandLine::fail(const std::string & message)
{
  std::cerr << program_ << ": error: " << message << "\n" <<
    "run " << program_ << " --help for the flags" << std::endl;
  exit_code_ = 2;
  return false;
}

bool CommandLine::parse(const std::vector<std::string> & args)
{
  for (std::size_t i = 0; i < args.size(); ) {
    const std::string & arg = args[i++];
    if (arg == "-h" || arg == "--help") {
      std::cout << help();
      exit_code_ = 0;
      return false;
    }
    if (arg.rfind("--", 0) != 0) {
      return fail("unexpected argument " + arg);
    }
    const std::string name = arg.substr(2);
    const Option * option = nullptr;
    for (const auto & [declared, candidate] : options_) {
      if (declared == name) {
        option = &candidate;
      }
    }
    if (option == nullptr) {
      return fail("unknown flag " + arg);
    }
    std::vector<std::string> & values = given_[name];
    values.clear();
    if (option->kind == Kind::SWITCH) {
      values.push_back("true");
      continue;
    }
    // A value may itself start with "-", as in --x -3.1, so only "--" ends a
    // list.
    while (i < args.size() && args[i].rfind("--", 0) != 0) {
      if (!valid(*option, args[i])) {
        std::string expected = metavar(option->kind);
        return fail(arg + " expects" + expected + ", got " + args[i]);
      }
      values.push_back(args[i++]);
      if (!option->many) {
        break;
      }
    }
    if (values.empty()) {
      return fail(arg + " needs a value");
    }
  }
  return true;
}

const std::vector<std::string> & CommandLine::values(const std::string & name) const
{
  const auto found = given_.find(name);
  if (found != given_.end()) {
    return found->second;
  }
  for (const auto & [declared, option] : options_) {
    if (declared == name) {
      return option.fallback;
    }
  }
  throw std::logic_error("flag --" + name + " was never declared");
}

bool CommandLine::has(const std::string & name) const
{
  return !values(name).empty();
}

bool CommandLine::on(const std::string & name) const
{
  return has(name) && values(name).front() == "true";
}

std::string CommandLine::text(const std::string & name) const
{
  return has(name) ? values(name).front() : "";
}

double CommandLine::number(const std::string & name) const
{
  return *to_number(values(name).at(0));
}

int CommandLine::integer(const std::string & name) const
{
  return static_cast<int>(number(name));
}

Point CommandLine::point(const std::string & name) const
{
  return *parse_point(values(name).at(0));
}

std::vector<double> CommandLine::numbers(const std::string & name) const
{
  std::vector<double> result;
  for (const std::string & value : values(name)) {
    result.push_back(*to_number(value));
  }
  return result;
}

std::vector<std::string> CommandLine::texts(const std::string & name) const
{
  return values(name);
}

std::vector<Point> CommandLine::points(const std::string & name) const
{
  std::vector<Point> result;
  for (const std::string & value : values(name)) {
    result.push_back(*parse_point(value));
  }
  return result;
}

std::string CommandLine::help() const
{
  std::string text = "usage: " + program_ + " [flags]\n\n" + summary_ + "\n\nflags:\n";
  for (const auto & [name, option] : options_) {
    std::string line = "  --" + name + metavar(option.kind) + (option.many ? " ..." : "");
    text += line + "\n      " + option.help;
    if (!option.fallback.empty()) {
      std::string fallback;
      for (const std::string & value : option.fallback) {
        fallback += (fallback.empty() ? "" : " ") + value;
      }
      text += " (default " + fallback + ")";
    }
    text += "\n";
  }
  return text;
}
}  // namespace go2_sim_tools

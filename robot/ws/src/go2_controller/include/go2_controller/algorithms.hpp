#pragma once

#include <map>
#include <string>

namespace go2_controller
{

struct Algorithm
{
  std::string package;
  std::string launch_file;
  bool uses_nav2;
};

inline const std::map<std::string, Algorithm> ALGORITHMS = {
  {"frontier_exploration", {"go2_self_exploration", "frontier_exploration.launch.py", true}},
};

inline const std::string DEFAULT_ALGORITHM = "frontier_exploration";

}

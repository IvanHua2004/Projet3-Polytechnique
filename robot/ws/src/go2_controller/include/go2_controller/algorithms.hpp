#pragma once

#include <map>
#include <string>

namespace go2_controller
{

struct Algorithm
{
  std::string package;
  std::string launch_file;
};

inline const std::map<std::string, Algorithm> ALGORITHMS = {
  {"straight_line", {"go2_algorithms", "straight_line.launch.py"}},
};

inline const std::string DEFAULT_ALGORITHM = "straight_line";

} 

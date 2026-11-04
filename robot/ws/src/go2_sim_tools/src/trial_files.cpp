// Copyright 2026 INF3995-102
#include "go2_sim_tools/trial_files.hpp"

#include <ctime>
#include <filesystem>
#include <string>

namespace go2_sim_tools
{
std::string trial_file(const std::string & path, const std::string & base)
{
  const std::filesystem::path given(path);
  const std::filesystem::path full = given.is_absolute() ? given : std::filesystem::path(base) /
    given;
  if (full.has_parent_path()) {
    std::filesystem::create_directories(full.parent_path());
  }
  return full.string();
}

std::string trial_input(const std::string & path, const std::string & base)
{
  const std::filesystem::path given(path);
  if (given.is_absolute()) {
    return path;
  }
  const std::filesystem::path inside = std::filesystem::path(base) / given;
  std::error_code error;
  return std::filesystem::exists(inside, error) ? inside.string() : path;
}

std::string default_trial_name(const std::string & name, const std::string & extension)
{
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local);
  return name + "_" + stamp + extension;
}
}  // namespace go2_sim_tools

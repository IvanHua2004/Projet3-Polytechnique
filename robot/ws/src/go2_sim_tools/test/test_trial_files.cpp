// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <string>

#include "go2_sim_tools/trial_files.hpp"

namespace
{
std::filesystem::path scratch()
{
  return std::filesystem::temp_directory_path() /
         ("go2_sim_tools_test_trial_files_" + std::to_string(::getpid()));
}
}  // namespace

TEST(TrialFile, a_bare_name_lands_in_the_trials_folder_which_is_created)
{
  const auto base = scratch();
  std::filesystem::remove_all(base);
  EXPECT_EQ(go2_sim_tools::trial_file("drops.csv", base.string()), (base / "drops.csv").string());
  EXPECT_TRUE(std::filesystem::is_directory(base));
  std::filesystem::remove_all(base);
}

TEST(TrialFile, a_relative_folder_is_kept_inside_it)
{
  const auto base = scratch();
  EXPECT_EQ(
    go2_sim_tools::trial_file("box/run1.csv", base.string()), (base / "box" / "run1.csv").string());
  EXPECT_TRUE(std::filesystem::is_directory(base / "box"));
  std::filesystem::remove_all(base);
}

TEST(TrialFile, an_absolute_path_is_left_alone)
{
  const auto path = scratch() / "elsewhere" / "out.csv";
  EXPECT_EQ(go2_sim_tools::trial_file(path.string(), "/nonexistent/base"), path.string());
  std::filesystem::remove_all(scratch());
}

TEST(TrialFile, each_kind_of_file_has_its_folder_in_the_workspace)
{
  EXPECT_EQ(std::string(go2_sim_tools::TRIALS_DIR), "/home/ws/trials");
  EXPECT_EQ(std::string(go2_sim_tools::CSV_DIR), "/home/ws/trials/csv");
  EXPECT_EQ(std::string(go2_sim_tools::MAPS_DIR), "/home/ws/trials/maps");
  EXPECT_EQ(std::string(go2_sim_tools::IMAGES_DIR), "/home/ws/trials/images");
}

TEST(TrialInput, a_bare_name_is_found_in_the_folder_first)
{
  const auto base = scratch();
  std::filesystem::create_directories(base);
  std::ofstream(base / "reference.yaml") << "image: reference.pgm\n";
  EXPECT_EQ(
    go2_sim_tools::trial_input("reference.yaml", base.string()),
    (base / "reference.yaml").string());
  std::filesystem::remove_all(base);
}

TEST(TrialInput, otherwise_the_path_is_left_as_given)
{
  const auto base = scratch();
  EXPECT_EQ(go2_sim_tools::trial_input("src/maps/arena.yaml", base.string()),
    "src/maps/arena.yaml");
  EXPECT_EQ(go2_sim_tools::trial_input("/abs/arena.yaml", base.string()), "/abs/arena.yaml");
}

TEST(DefaultTrialName, names_the_tool_and_the_time)
{
  EXPECT_TRUE(
    std::regex_match(
      go2_sim_tools::default_trial_name("obstacle_drop"),
      std::regex(R"(obstacle_drop_\d{8}_\d{6}\.csv)")));
  EXPECT_TRUE(
    std::regex_match(
      go2_sim_tools::default_trial_name("world", ""), std::regex(R"(world_\d{8}_\d{6})")));
}

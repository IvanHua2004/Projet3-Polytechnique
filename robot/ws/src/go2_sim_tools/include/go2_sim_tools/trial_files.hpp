// Copyright 2026 INF3995-102
//
// Where the test tools keep what they make: /home/ws/trials, robot/ws/trials on
// the host, which git ignores. One folder per kind of file.
#pragma once

#include <string>

namespace go2_sim_tools
{
constexpr char TRIALS_DIR[] = "/home/ws/trials";
constexpr char CSV_DIR[] = "/home/ws/trials/csv";
constexpr char MAPS_DIR[] = "/home/ws/trials/maps";
constexpr char IMAGES_DIR[] = "/home/ws/trials/images";


std::string trial_file(const std::string & path, const std::string & base = CSV_DIR);

std::string trial_input(const std::string & path, const std::string & base = MAPS_DIR);


std::string default_trial_name(const std::string & name, const std::string & extension = ".csv");
}  // namespace go2_sim_tools

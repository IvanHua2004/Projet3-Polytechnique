// Copyright 2026 INF3995-102
//
// Where the test tools keep what they make: /home/ws/trials, robot/ws/trials on
// the host, which git ignores. One folder per kind of file.
#pragma once

#include <string>

namespace go2_nav
{
constexpr char TRIALS_DIR[] = "/home/ws/trials";
constexpr char CSV_DIR[] = "/home/ws/trials/csv";         // every tool's results
constexpr char MAPS_DIR[] = "/home/ws/trials/maps";       // map_world's references
constexpr char IMAGES_DIR[] = "/home/ws/trials/images";   // compare_maps' pictures

// A file to write: path itself when absolute, otherwise path inside base. Its
// folders are created on the way; throws std::filesystem::filesystem_error
// when they cannot be.
std::string trial_file(const std::string & path, const std::string & base = CSV_DIR);

// A file to read: path itself when absolute; otherwise path inside base when
// there is one there, so a bare name finds what the tools saved, and path as
// given, from the working directory, when there is not.
std::string trial_input(const std::string & path, const std::string & base = MAPS_DIR);

// "<name>_YYYYMMDD_HHMMSS<extension>", from the local wall clock, so every run
// keeps its own file unless told otherwise.
std::string default_trial_name(const std::string & name, const std::string & extension = ".csv");
}  // namespace go2_nav

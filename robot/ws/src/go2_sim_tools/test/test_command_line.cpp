// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "go2_sim_tools/command_line.hpp"

using go2_sim_tools::CommandLine;

namespace
{
CommandLine tool()
{
  CommandLine cli("tool", "A tool.");
  cli.add("x", CommandLine::Kind::NUMBER, "goal x");
  cli.add("from", CommandLine::Kind::POINT, "start", {"0,0"});
  cli.add("lead", CommandLine::Kind::NUMBER, "leads", {"1.5"}, true);
  cli.add("repeat", CommandLine::Kind::INTEGER, "repeats", {"1"});
  cli.add("suggest", CommandLine::Kind::SWITCH, "suggest");
  cli.add("world", CommandLine::Kind::TEXT, "world");
  return cli;
}
}  // namespace

TEST(CommandLine, fallbacks_hold_until_a_flag_is_given)
{
  CommandLine cli = tool();
  ASSERT_TRUE(cli.parse({}));
  EXPECT_FALSE(cli.has("x"));
  EXPECT_FALSE(cli.has("world"));
  EXPECT_FALSE(cli.on("suggest"));
  EXPECT_EQ(cli.point("from"), (go2_sim_tools::Point{0.0, 0.0}));
  EXPECT_EQ(cli.numbers("lead"), std::vector<double>{1.5});
  EXPECT_EQ(cli.integer("repeat"), 1);
}

TEST(CommandLine, a_negative_number_is_a_value_not_a_flag)
{
  CommandLine cli = tool();
  ASSERT_TRUE(cli.parse({"--x", "-3.1", "--from", "-1,2.5"}));
  EXPECT_DOUBLE_EQ(cli.number("x"), -3.1);
  EXPECT_EQ(cli.point("from"), (go2_sim_tools::Point{-1.0, 2.5}));
}

TEST(CommandLine, a_list_runs_until_the_next_flag)
{
  CommandLine cli = tool();
  ASSERT_TRUE(cli.parse({"--lead", "1.0", "1.5", "2.0", "--suggest", "--world", "a.sdf"}));
  EXPECT_EQ(cli.numbers("lead"), (std::vector<double>{1.0, 1.5, 2.0}));
  EXPECT_TRUE(cli.on("suggest"));
  EXPECT_EQ(cli.text("world"), "a.sdf");
}

TEST(CommandLine, bad_input_fails_with_exit_code_2)
{
  for (const std::vector<std::string> & args : std::vector<std::vector<std::string>>{
    {"--nope"}, {"--x"}, {"--x", "abc"}, {"--from", "1"}, {"--repeat", "1.5"},
    {"--x", "1", "2"}, {"stray"}})
  {
    CommandLine cli = tool();
    EXPECT_FALSE(cli.parse(args)) << args.front();
    EXPECT_EQ(cli.exit_code(), 2) << args.front();
  }
}

TEST(CommandLine, help_lists_every_flag_and_exits_cleanly)
{
  CommandLine cli = tool();
  testing::internal::CaptureStdout();
  EXPECT_FALSE(cli.parse({"--help"}));
  const std::string help = testing::internal::GetCapturedStdout();
  EXPECT_EQ(cli.exit_code(), 0);
  for (const char * flag : {"--x NUMBER", "--from X,Y", "--lead NUMBER ...", "--suggest"}) {
    EXPECT_NE(help.find(flag), std::string::npos) << flag;
  }
  EXPECT_NE(help.find("(default 0,0)"), std::string::npos);
}

TEST(CommandLine, a_point_needs_two_numbers)
{
  EXPECT_FALSE(CommandLine::parse_point("1").has_value());
  EXPECT_FALSE(CommandLine::parse_point("1,").has_value());
  EXPECT_FALSE(CommandLine::parse_point("a,b").has_value());
  EXPECT_EQ(*CommandLine::parse_point("1,-2"), (go2_sim_tools::Point{1.0, -2.0}));
}

TEST(CommandLine, a_text_list_keeps_every_word)
{
  CommandLine cli("tool", "A tool.");
  cli.add("robots", CommandLine::Kind::TEXT, "robots", {}, true);
  ASSERT_TRUE(cli.parse({"--robots", "go2_1", "go2_2"}));
  EXPECT_EQ(cli.texts("robots"), (std::vector<std::string>{"go2_1", "go2_2"}));
  CommandLine empty("tool", "A tool.");
  empty.add("robots", CommandLine::Kind::TEXT, "robots", {}, true);
  ASSERT_TRUE(empty.parse({}));
  EXPECT_TRUE(empty.texts("robots").empty());
}

TEST(CommandLine, a_point_list_keeps_every_point_negatives_included)
{
  CommandLine cli("tool", "A tool.");
  cli.add("at", CommandLine::Kind::POINT, "drop points", {}, true);
  ASSERT_TRUE(cli.parse({"--at", "1,2", "-3.5,0.25"}));
  EXPECT_EQ(cli.points("at"), (std::vector<go2_sim_tools::Point>{{1.0, 2.0}, {-3.5, 0.25}}));
  CommandLine bad("tool", "A tool.");
  bad.add("at", CommandLine::Kind::POINT, "drop points", {}, true);
  EXPECT_FALSE(bad.parse({"--at", "1,2", "3"}));
}

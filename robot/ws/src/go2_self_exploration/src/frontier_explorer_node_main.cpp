// Copyright 2026 INF3995-102
#include "go2_self_exploration/frontier_explorer_node.hpp"

int main(int argc, char ** argv)
{
  constexpr auto SPIN_PERIOD = std::chrono::milliseconds(100);
  constexpr auto LAST_STATE_FLUSH_DELAY = std::chrono::milliseconds(200);

  rclcpp::init(argc, argv);
  auto node = std::make_shared<go2_self_exploration::FrontierExplorerNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok()) {
    executor.spin_once(SPIN_PERIOD);
  }

  rclcpp::sleep_for(LAST_STATE_FLUSH_DELAY);
  rclcpp::shutdown();
  return 0;
}

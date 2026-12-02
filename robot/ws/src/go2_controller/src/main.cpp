// Copyright 2026 INF3995-102
#include <chrono>
#include <csignal>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "go2_controller/node_controller.hpp"

namespace
{

constexpr auto SPIN_PERIOD = std::chrono::milliseconds(100);

volatile std::sig_atomic_t g_stop_requested = 0;

void request_stop([[maybe_unused]] int signal_number)
{
  g_stop_requested = 1;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  auto node = std::make_shared<go2_controller::NodeController>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok() && g_stop_requested == 0) {
    executor.spin_once(SPIN_PERIOD);
  }

  node->shutdown();
  rclcpp::shutdown();
  return 0;
}

// Copyright 2026 INF3995-102
//
// Gazebo's clock on the ROS /clock topic, `rate` times per simulated second
// (250 by default) rather than at every 1 ms physics step, as ros_gz_bridge
// would.
//
// Every node with use_sim_time handles every /clock message, and two robots
// run some sixty such nodes. At 1000, two robots exploring with the Gazebo
// window open kept 13.5 of 16 cores busy and ran at 0.46 of real time; at 250,
// 9.1 cores and 0.87 (0.77 against 0.96 without the window). Nothing needs the
// clock finer: the fastest timer on simulated time ticks at 100 Hz, and the
// leg controllers keep Gazebo's own time (go2_controller).
//
// world.launch.py starts one per simulated world.

#include <gz/msgs/clock.pb.h>

#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>

#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "go2_sim_tools/clock_throttle.hpp"

namespace go2_sim_tools
{
class ClockRelay : public rclcpp::Node
{
public:
  // Throws when rate is not positive, or Gazebo's /clock cannot be subscribed.
  ClockRelay()
  : Node("clock_relay"),
    throttle_(period_ns(declare_parameter<double>("rate", 250.0)))
  {
    // Reliable, as ros_gz_bridge publishes it: a best-effort /clock would be
    // ignored by any node that subscribes reliably.
    publisher_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    if (!gz_node_.Subscribe("/clock", &ClockRelay::relay, this)) {
      throw std::runtime_error("cannot subscribe to Gazebo's /clock");
    }
    RCLCPP_INFO(
      get_logger(), "relaying Gazebo's /clock at %.0f Hz of simulated time",
      get_parameter("rate").as_double());
  }

private:
  static int64_t period_ns(double rate)
  {
    if (rate <= 0.0) {
      throw std::runtime_error("rate must be positive");
    }
    return static_cast<int64_t>(1e9 / rate);
  }

  void relay(const gz::msgs::Clock & clock)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const int64_t sim_ns = clock.sim().sec() * 1000000000LL + clock.sim().nsec();
    if (!throttle_.pass(sim_ns)) {
      return;
    }
    rosgraph_msgs::msg::Clock message;
    message.clock.sec = static_cast<int32_t>(clock.sim().sec());
    message.clock.nanosec = static_cast<uint32_t>(clock.sim().nsec());
    publisher_->publish(message);
  }

  std::mutex mutex_;
  ClockThrottle throttle_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr publisher_;
  // Last, so its callbacks stop before the members they use are destroyed.
  gz::transport::Node gz_node_;
};
}  // namespace go2_sim_tools

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<go2_sim_tools::ClockRelay>());
  } catch (const std::exception & error) {
    std::cerr << "clock_relay: " << error.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}

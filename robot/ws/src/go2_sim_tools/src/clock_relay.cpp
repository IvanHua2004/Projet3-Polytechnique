// Copyright 2026 INF3995-102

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
  ClockRelay()
  : Node("clock_relay"),
    throttle_(period_ns(declare_parameter<double>("rate", 250.0)))
  {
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
    if (rate <= 0.0 || rate > 1e9) {
      throw std::runtime_error("rate must be positive, and at most one tick per nanosecond");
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

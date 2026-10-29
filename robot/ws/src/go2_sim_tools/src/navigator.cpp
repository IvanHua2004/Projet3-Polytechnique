// Copyright 2026 INF3995-102
#include "go2_sim_tools/navigator.hpp"

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace go2_sim_tools
{
using namespace std::chrono_literals;

Navigator::Navigator(const std::string & name, const rclcpp::NodeOptions & options)
: Node(name, options)
{
  client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    // Relative, so --ros-args -r __ns:=/go2_1 points the tool at that robot.
    "odom/ground_truth", 10,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      odom_ = *msg;
      on_odom(*msg);
    });
}

void Navigator::on_odom(const nav_msgs::msg::Odometry &)
{
}

void Navigator::attach()
{
  if (!attached_) {
    executor_.add_node(get_node_base_interface());
    attached_ = true;
  }
}

void Navigator::spin_once(std::chrono::nanoseconds timeout)
{
  attach();
  executor_.spin_once(timeout);
}

std::optional<Point> Navigator::position() const
{
  if (!odom_) {
    return std::nullopt;
  }
  return Point{odom_->pose.pose.position.x, odom_->pose.pose.position.y};
}

std::optional<bool> Navigator::upright() const
{
  if (!odom_) {
    return std::nullopt;
  }
  return odom_->pose.pose.position.z > UPRIGHT_HEIGHT;
}

bool Navigator::wait_until_settled(double timeout)
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::duration<double>(timeout);
  std::optional<Clock::time_point> stable_since;
  while (rclcpp::ok() && Clock::now() < deadline) {
    spin_once(200ms);
    if (upright().value_or(false)) {
      stable_since = stable_since.value_or(Clock::now());
      if (Clock::now() - *stable_since > std::chrono::duration<double>(SETTLE_SECONDS)) {
        return true;
      }
    } else {
      stable_since.reset();
    }
  }
  return false;
}

Navigator::GoalHandle::SharedPtr Navigator::send(double x, double y, FeedbackCallback feedback)
{
  while (rclcpp::ok() && !client_->wait_for_action_server(1s)) {
    RCLCPP_INFO(get_logger(), "waiting for navigate_to_pose");
  }
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = x;
  goal.pose.pose.position.y = y;
  goal.pose.pose.orientation.w = 1.0;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  if (feedback) {
    options.feedback_callback =
      [feedback = std::move(feedback)](
      GoalHandle::SharedPtr, const std::shared_ptr<const Feedback> message) {
        feedback(*message);
      };
  }
  auto sent = client_->async_send_goal(goal, options);
  if (spin_until(sent, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
    return nullptr;
  }
  return sent.get();
}

void Navigator::cancel(const GoalHandle::SharedPtr & handle)
{
  if (rclcpp::ok()) {
    spin_until(client_->async_cancel_goal(handle), 5s);
  }
}

std::string Navigator::outcome(const GoalHandle::WrappedResult & result)
{
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return "reached";
  }
  return "failed (" +
         (result.result ? std::to_string(result.result->error_code) : std::string("?")) + ")";
}

std::string Navigator::go(double x, double y, double timeout)
{
  const GoalHandle::SharedPtr handle = send(x, y);
  if (!handle) {
    return "rejected";
  }
  auto result = client_->async_get_result(handle);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (rclcpp::ok() && result.wait_for(0s) != std::future_status::ready) {
    spin_once(200ms);
    if (upright() == false) {
      cancel(handle);
      return "fell";
    }
    if (std::chrono::steady_clock::now() > deadline) {
      cancel(handle);
      return "timeout";
    }
  }
  if (!rclcpp::ok()) {
    return "interrupted";
  }
  return outcome(result.get());
}
}  // namespace go2_sim_tools

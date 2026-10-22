// Copyright 2026 INF3995-102
//
// A Nav2 action client that gives up when the robot goes down.
//
// Shared by go2_nav's hand-run tools. It spins itself, one step at a time, so a
// tool can be written as a plain sequence of goals with every callback running
// on the same thread as that sequence, and nothing needing a lock.
#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "go2_nav/world_geometry.hpp"

namespace go2_nav
{
class Navigator : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Feedback = NavigateToPose::Feedback;
  using FeedbackCallback = std::function<void (const Feedback &)>;

  // A standing Go2 holds its base about 0.24 m up, a fallen one about 0.10 m.
  static constexpr double UPRIGHT_HEIGHT = 0.18;
  // How long the robot has to stand still before it counts as settled.
  static constexpr double SETTLE_SECONDS = 8.0;

  explicit Navigator(
    const std::string & name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // The robot's ground-truth (x, y), or nothing if no odometry has arrived.
  std::optional<Point> position() const;
  // Whether the robot is standing, or nothing if nothing is known.
  std::optional<bool> upright() const;
  // CHAMP needs a moment after the controllers activate.
  bool wait_until_settled(double timeout = 120.0);

  // Send one goal in the map frame; return its handle, or nullptr if refused.
  GoalHandle::SharedPtr send(double x, double y, FeedbackCallback feedback = nullptr);
  // Send one goal and report how it ended: reached, rejected, fell, timeout,
  // or failed with Nav2's error code.
  std::string go(double x, double y, double timeout);
  // Cancel a goal and wait, briefly, for Nav2 to agree.
  void cancel(const GoalHandle::SharedPtr & handle);

  // Run whatever callbacks are ready, waiting at most timeout for one.
  void spin_once(std::chrono::nanoseconds timeout);
  template<typename FutureT>
  rclcpp::FutureReturnCode spin_until(const FutureT & future, std::chrono::nanoseconds timeout)
  {
    attach();
    return executor_.spin_until_future_complete(future, timeout);
  }

  // How a finished goal ended, in the words go() uses.
  static std::string outcome(const GoalHandle::WrappedResult & result);

protected:
  // Called for every ground-truth message, after position and upright update.
  virtual void on_odom(const nav_msgs::msg::Odometry & msg);

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;

private:
  void attach();

  rclcpp::executors::SingleThreadedExecutor executor_;
  bool attached_{false};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  std::optional<nav_msgs::msg::Odometry> odom_;
};
}  // namespace go2_nav

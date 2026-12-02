// Copyright 2026 INF3995-102
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "go2_state_manager/constants.hpp"
#include "go2_state_manager/internals.hpp"
#include "go2_state_manager/ros_types.hpp"
#include "go2_state_manager/state_machine.hpp"
#include "go2_state_manager/trajectory_follower.hpp"
#include "go2_state_manager/walk_observer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace go2_state_manager
{

class Patrol final : public WalkObserver
{
public:
  struct Config
  {
    std::string robot_id;
    double dwell_seconds{defaults::PATROL_DWELL_SECONDS};
  };

  Patrol(
    rclcpp::Node & node, StateMachine & state_machine, TrajectoryFollower & trajectory,
    const Config & config);

  void start(const std::vector<geometry_msgs::msg::Point> & checkpoints);
  // The last walk is a patrol, under way or over.
  bool active() const;
  bool running() const;

  std::string label(std::size_t index) const override;
  void reached() override;
  bool skip_unreachable(const std::string & message) override;
  std::string gave_up_message() const override;
  void abandoned() override;
  void fill(TrajectoryStatus & status) const override;

STATE_MANAGER_INTERNALS:
  void camera_callback(const sensor_msgs::msg::Image::SharedPtr message);
  void finish_dwell();
  void stop_dwell();
  void publish_snapshot();
  void next_checkpoint();

  rclcpp::Node & node_;
  StateMachine & state_machine_;
  TrajectoryFollower & trajectory_;
  Config config_;
  uint32_t lap_{0};
  // Checkpoints given up on in a row: once it is all of them, nothing is reachable.
  std::size_t skipped_{0};
  // The last camera frame received during the pause at a checkpoint.
  sensor_msgs::msg::Image::SharedPtr last_frame_;
  rclcpp::Publisher<PatrolSnapshot>::SharedPtr snapshot_publisher_;
  // Only while the robot pauses at a checkpoint: a raw frame ten times a
  // second is too much to take in for nothing the rest of the time.
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_subscription_;
  rclcpp::TimerBase::SharedPtr dwell_timer_;
};

}  // namespace go2_state_manager

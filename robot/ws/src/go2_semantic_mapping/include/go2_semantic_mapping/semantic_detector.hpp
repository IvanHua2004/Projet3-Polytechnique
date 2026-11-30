// Copyright 2026 INF3995-102
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "go2_msgs/msg/robot_state.hpp"
#include "go2_msgs/msg/semantic_object_array.hpp"
#include "go2_semantic_mapping/color_segmenter.hpp"
#include "go2_semantic_mapping/localization.hpp"
#include "go2_semantic_mapping/object_tracker.hpp"
#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace go2_semantic_mapping
{

class SemanticDetector final : public rclcpp::Node
{
public:
  explicit SemanticDetector(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Image = sensor_msgs::msg::Image;
  using LaserScan = sensor_msgs::msg::LaserScan;
  using RobotState = go2_msgs::msg::RobotState;
  using SemanticObjectArray = go2_msgs::msg::SemanticObjectArray;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, LaserScan>;

  void on_frame(const Image::ConstSharedPtr & image, const LaserScan::ConstSharedPtr & scan);
  void on_state(const RobotState::ConstSharedPtr & message);
  std::optional<Pose2D> lookup_pose(
    const std::string & target_frame, const std::string & source_frame,
    const builtin_interfaces::msg::Time & stamp);
  void publish(const std::vector<TrackedObject> & objects);

  std::string map_frame_;
  std::string camera_frame_;
  double horizontal_fov_;
  rclcpp::Duration process_period_;
  rclcpp::Duration tf_timeout_;
  SegmenterConfig segmenter_config_;
  ObjectTracker tracker_;
  std::optional<rclcpp::Time> last_processed_;
  std::vector<TrackedObject> last_published_;
  bool published_once_{false};
  std::optional<uint8_t> last_state_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  message_filters::Subscriber<Image> image_subscriber_;
  message_filters::Subscriber<LaserScan> scan_subscriber_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  rclcpp::Subscription<RobotState>::SharedPtr state_subscription_;
  rclcpp::Publisher<SemanticObjectArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr republish_timer_;
};

}  // namespace go2_semantic_mapping

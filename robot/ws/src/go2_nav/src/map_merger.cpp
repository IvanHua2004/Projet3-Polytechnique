// Copyright 2026 INF3995-102

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include "go2_nav/map_merge.hpp"

namespace go2_nav
{
namespace
{
using nav_msgs::msg::OccupancyGrid;

rclcpp::QoS map_qos()
{
  return rclcpp::QoS(1).reliable().transient_local();
}
}  // namespace

class MapMerger : public rclcpp::Node
{
public:
  explicit MapMerger(const rclcpp::NodeOptions & options)
  : Node("map_merger", options),
    tf_buffer_(get_clock())
  {
    merged_frame_ = declare_parameter<std::string>("merged_frame", "map");
    const double publish_period = declare_parameter<double>("publish_period", 1.0);
    publisher_ = create_publisher<OccupancyGrid>("/map", map_qos());
    tf_static_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", tf2_ros::StaticListenerQoS(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
        for (const auto & transform : message->transforms) {
          tf_buffer_.setTransform(transform, "tf_static", true);
        }
      });
    std::istringstream robots(declare_parameter<std::string>("robots", ""));
    for (std::string robot; std::getline(robots, robot, ','); ) {
      if (robot.empty()) {
        continue;
      }
      map_subscriptions_.push_back(
        create_subscription<OccupancyGrid>(
          "/" + robot + "/map", map_qos(),
          [this, robot](OccupancyGrid::ConstSharedPtr grid) {latest_maps_[robot] = grid;}));
    }
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(publish_period),
      [this]() {publish_merged_map();});
  }

private:
  std::optional<PlacedGrid> place(const OccupancyGrid & grid)
  {
    geometry_msgs::msg::Transform frame;
    try {
      frame = tf_buffer_.lookupTransform(
        merged_frame_, grid.header.frame_id, tf2::TimePointZero).transform;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    const auto & origin = grid.info.origin;
    return place_grid(
      grid.data, static_cast<int>(grid.info.width), grid.info.resolution,
      origin.position.x, origin.position.y,
      yaw_of(
        origin.orientation.x, origin.orientation.y, origin.orientation.z, origin.orientation.w),
      frame.translation.x, frame.translation.y,
      yaw_of(frame.rotation.x, frame.rotation.y, frame.rotation.z, frame.rotation.w));
  }

  void publish_merged_map()
  {
    std::vector<PlacedGrid> placed;
    for (const auto & [robot, grid] : latest_maps_) {
      if (auto placed_grid = place(*grid)) {
        placed.push_back(std::move(*placed_grid));
      }
    }
    if (placed.empty()) {
      return;
    }
    const double resolution = std::min_element(
      placed.begin(), placed.end(), [](const PlacedGrid & a, const PlacedGrid & b) {
        return a.resolution < b.resolution;
      })->resolution;
    auto merged = merge_grids(placed, resolution);
    if (!merged || merged == last_published_) {
      return;
    }

    OccupancyGrid message;
    message.header.stamp = now();
    message.header.frame_id = merged_frame_;
    message.info.map_load_time = message.header.stamp;
    message.info.resolution = static_cast<float>(resolution);
    message.info.width = static_cast<uint32_t>(merged->width);
    message.info.height = static_cast<uint32_t>(merged->height);
    message.info.origin.position.x = merged->x;
    message.info.origin.position.y = merged->y;
    message.info.origin.orientation.w = 1.0;
    message.data = merged->cells;
    publisher_->publish(message);
    last_published_ = std::move(merged);
  }

  std::string merged_frame_;
  tf2_ros::Buffer tf_buffer_;
  std::map<std::string, OccupancyGrid::ConstSharedPtr> latest_maps_;
  std::optional<MergedGrid> last_published_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_subscription_;
  std::vector<rclcpp::Subscription<OccupancyGrid>::SharedPtr> map_subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_nav::MapMerger>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}

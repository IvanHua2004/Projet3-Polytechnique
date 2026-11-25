// Copyright 2026 INF3995-102
#include "go2_nav/cliff_layer.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace go2_nav
{
void CliffLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("cliff_layer: the costmap's node is gone");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("cliff_edges")));
  declareParameter("keep_beyond", rclcpp::ParameterValue(0.0));
  std::string topic;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".keep_beyond", keep_beyond_);

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic, rclcpp::QoS(1),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr edges) {on_edges(edges);}, options);
  current_ = true;
}

void CliffLayer::on_edges(sensor_msgs::msg::PointCloud2::ConstSharedPtr edges)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  edges_ = std::move(edges);
}

std::optional<std::vector<CliffLayer::Cell>> CliffLayer::placed_edges()
{
  sensor_msgs::msg::PointCloud2::ConstSharedPtr edges;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    edges = edges_;
  }
  std::vector<Cell> cells;
  if (!edges) {
    return cells;
  }
  tf2::Transform to_global = tf2::Transform::getIdentity();
  const std::string & global_frame = layered_costmap_->getGlobalFrameID();
  if (edges->header.frame_id != global_frame) {
    try {
      const auto & t = tf_->lookupTransform(
        global_frame, edges->header.frame_id, tf2::TimePointZero).transform;
      to_global = tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "cliff_layer: keeping the last edges: %s", error.what());
      return std::nullopt;
    }
  }
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  cells.reserve(static_cast<std::size_t>(edges->width) * edges->height);
  sensor_msgs::PointCloud2ConstIterator<float> x(*edges, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(*edges, "y");
  for (; x != x.end(); ++x, ++y) {
    if (!std::isfinite(*x) || !std::isfinite(*y)) {
      continue;
    }
    const tf2::Vector3 placed = to_global * tf2::Vector3(*x, *y, 0.0);
    cells.emplace_back(
      static_cast<std::int64_t>(std::floor(placed.x() / resolution)),
      static_cast<std::int64_t>(std::floor(placed.y() / resolution)));
  }
  return cells;
}

void CliffLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  const auto centre = [resolution](const Cell & cell) {
      return std::make_pair(
        (static_cast<double>(cell.first) + 0.5) * resolution,
        (static_cast<double>(cell.second) + 0.5) * resolution);
    };
  const auto touch = [&](const std::set<Cell> & cells) {
      for (const Cell & cell : cells) {
        const auto [x, y] = centre(cell);
        *min_x = std::min(*min_x, x);
        *min_y = std::min(*min_y, y);
        *max_x = std::max(*max_x, x);
        *max_y = std::max(*max_y, y);
      }
    };
  // The previous marks are inside the bounds too, so the ones dropped get cleared.
  touch(marked_);
  if (!enabled_) {
    marked_.clear();
    return;
  }
  const std::optional<std::vector<Cell>> placed = placed_edges();
  if (!placed) {
    return;
  }
  std::set<Cell> marks(placed->begin(), placed->end());
  if (keep_beyond_ > 0.0) {
    for (const Cell & cell : marked_) {
      const auto [x, y] = centre(cell);
      if (std::hypot(x - robot_x, y - robot_y) > keep_beyond_) {
        marks.insert(cell);
      }
    }
  }
  touch(marks);
  marked_ = std::move(marks);
}

void CliffLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  for (const Cell & cell : marked_) {
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!master_grid.worldToMap(
        (static_cast<double>(cell.first) + 0.5) * resolution,
        (static_cast<double>(cell.second) + 0.5) * resolution, mx, my))
    {
      continue;
    }
    const int i = static_cast<int>(mx);
    const int j = static_cast<int>(my);
    if (i >= min_i && i < max_i && j >= min_j && j < max_j) {
      master_grid.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
}
}  // namespace go2_nav

PLUGINLIB_EXPORT_CLASS(go2_nav::CliffLayer, nav2_costmap_2d::Layer)

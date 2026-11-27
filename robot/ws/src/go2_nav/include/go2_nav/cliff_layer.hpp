// Copyright 2026 INF3995-102
// Nav2 costmap layer marking the edges cliff_guard remembers as lethal.
#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/layer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace go2_nav
{
// Unlike an ObstacleLayer with clearing off, the marks follow cliff_guard's
// memory: an edge it clears is cleared here too, so a false edge cannot block a
// corridor for the whole mission.
class CliffLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void reset() override {}
  // cliff_guard republishes its edges at every look: nothing to clear.
  bool isClearable() override {return false;}
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i,
    int max_j) override;

  // Subscription callback, public for the tests.
  void on_edges(sensor_msgs::msg::PointCloud2::ConstSharedPtr edges);

private:
  using Cell = std::pair<std::int64_t, std::int64_t>;

  // Cells of the latest edges in the costmap's frame; nothing if the transform
  // is not available.
  std::optional<std::vector<Cell>> placed_edges();

  // cliff_guard forgets edges 3 m away because odometry drifts, not because
  // the ground came back: marks further than this from the robot are kept (m).
  // Zero mirrors cliff_guard exactly.
  double keep_beyond_{0.0};

  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr edges_;
  std::set<Cell> marked_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};
}  // namespace go2_nav

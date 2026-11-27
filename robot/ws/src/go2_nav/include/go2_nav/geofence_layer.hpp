// Copyright 2026 INF3995-102
#pragma once

#include <mutex>
#include <optional>

#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <rclcpp/rclcpp.hpp>

#include "go2_nav/geofence.hpp"

namespace go2_nav
{
// While the robot's whole body is inside the safety zone, a band along its edge is lethal and
// the rest of the outside inscribed: as blocking, without feeding the inflation layer a whole
// map of lethal cells. While the robot's centre is outside, the outside costs cost_while_outside
// (passable), so the planner brings it in. In between the layer keeps what it had; the escape
// recovery drives the robot inwards.
class GeofenceLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void reset() override {full_update_ = true;}
  bool isClearable() override {return false;}
  void matchSize() override {full_update_ = true;}
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i,
    int max_j) override;

  // Subscription callback, public for the tests. No vertex removes the zone.
  void on_zone(geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone);

private:
  // False when the transform is missing: the last zone placed stays.
  bool place_zone(
    std::optional<Geofence> & placed,
    geometry_msgs::msg::PolygonStamped::ConstSharedPtr & message);
  bool same_as_placed(const std::optional<Geofence> & zone) const;

  unsigned char cost_while_outside_{200};
  bool full_update_{true};
  bool strict_{false};

  std::mutex mutex_;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone_;
  std::optional<Geofence> placed_;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr placed_message_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr subscription_;
};
}  // namespace go2_nav

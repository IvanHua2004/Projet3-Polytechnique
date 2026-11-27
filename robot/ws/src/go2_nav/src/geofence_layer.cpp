// Copyright 2026 INF3995-102
#include "go2_nav/geofence_layer.hpp"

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

namespace go2_nav
{
namespace
{
constexpr int DEFAULT_COST_WHILE_OUTSIDE = 200;
constexpr int WARNING_THROTTLE_MS = 5000;
// Lethal cells along the zone's edge, in strict mode.
constexpr int LETHAL_BAND = 2;

int clamp_column(double column, int low, int high)
{
  return static_cast<int>(std::clamp(column, static_cast<double>(low), static_cast<double>(high)));
}
}  // namespace

void GeofenceLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("geofence_layer: the costmap's node is gone");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("geofence")));
  declareParameter("cost_while_outside", rclcpp::ParameterValue(DEFAULT_COST_WHILE_OUTSIDE));
  std::string topic;
  int cost_while_outside = DEFAULT_COST_WHILE_OUTSIDE;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".cost_while_outside", cost_while_outside);
  cost_while_outside_ = static_cast<unsigned char>(
    std::clamp(cost_while_outside, 0, static_cast<int>(nav2_costmap_2d::MAX_NON_OBSTACLE)));

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  subscription_ = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone) {on_zone(zone);}, options);
  current_ = true;
}

void GeofenceLayer::on_zone(geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  zone_ = std::move(zone);
}

bool GeofenceLayer::place_zone(
  std::optional<Geofence> & placed, geometry_msgs::msg::PolygonStamped::ConstSharedPtr & message)
{
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr zone;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    zone = zone_;
  }
  message = zone;
  placed.reset();
  if (!zone || zone->polygon.points.empty()) {
    return true;
  }
  tf2::Transform to_global = tf2::Transform::getIdentity();
  const std::string & global_frame = layered_costmap_->getGlobalFrameID();
  if (!zone->header.frame_id.empty() && zone->header.frame_id != global_frame) {
    try {
      const auto & t = tf_->lookupTransform(
        global_frame, zone->header.frame_id, tf2::TimePointZero).transform;
      to_global = tf2::Transform(
        tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, WARNING_THROTTLE_MS, "geofence_layer: keeping the last zone: %s",
        error.what());
      return false;
    }
  }
  std::vector<ZonePoint> vertices;
  vertices.reserve(zone->polygon.points.size());
  for (const auto & point : zone->polygon.points) {
    const tf2::Vector3 at = to_global * tf2::Vector3(point.x, point.y, 0.0);
    vertices.push_back({at.x(), at.y()});
  }
  std::string why;
  placed = Geofence::from(vertices, &why);
  if (!placed) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, WARNING_THROTTLE_MS, "geofence_layer: ignoring the zone: %s",
      why.c_str());
  }
  return true;
}

bool GeofenceLayer::same_as_placed(const std::optional<Geofence> & zone) const
{
  if (!zone || !placed_) {
    return !zone && !placed_;
  }
  const auto & now = zone->vertices();
  const auto & before = placed_->vertices();
  if (now.size() != before.size()) {
    return false;
  }
  // Moved by less than half a cell, it covers the same cells.
  const double tolerance = layered_costmap_->getCostmap()->getResolution() / 2.0;
  for (std::size_t i = 0; i < now.size(); ++i) {
    if (std::hypot(now[i].x - before[i].x, now[i].y - before[i].y) > tolerance) {
      return false;
    }
  }
  return true;
}

void GeofenceLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  std::optional<Geofence> zone;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr message;
  if (enabled_ && !place_zone(zone, message)) {
    zone = placed_;
    message = placed_message_;
  }
  const bool same_zone = same_as_placed(zone);
  // Decided before TF: SLAM moving odom under the map is not a new zone.
  const bool new_zone = message != placed_message_ &&
    (!message || !placed_message_ || message->polygon != placed_message_->polygon);
  bool strict = false;
  if (zone) {
    const ZonePoint robot{robot_x, robot_y};
    if (zone->contains(robot, layered_costmap_->getInscribedRadius())) {
      strict = true;
    } else if (zone->contains(robot)) {
      strict = !new_zone && strict_;
    }
  }
  // Outside the zone is the whole costmap but the zone; a rolling window also moves every update.
  const bool changed = !same_zone || strict != strict_ || full_update_;
  if ((zone || placed_) && (changed || layered_costmap_->isRolling())) {
    const nav2_costmap_2d::Costmap2D & costmap = *layered_costmap_->getCostmap();
    *min_x = std::min(*min_x, costmap.getOriginX());
    *min_y = std::min(*min_y, costmap.getOriginY());
    *max_x = std::max(*max_x, costmap.getOriginX() + costmap.getSizeInMetersX());
    *max_y = std::max(*max_y, costmap.getOriginY() + costmap.getSizeInMetersY());
  }
  if (zone && !strict_ && strict) {
    RCLCPP_INFO(logger_, "geofence_layer: robot inside the safety zone, outside it is lethal");
  } else if (zone && strict_ && !strict && !new_zone) {
    RCLCPP_WARN(logger_, "geofence_layer: robot outside the safety zone, heading back in");
  }
  placed_ = std::move(zone);
  placed_message_ = std::move(message);
  strict_ = strict;
  full_update_ = false;
}

void GeofenceLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !placed_ || min_i >= max_i) {
    return;
  }
  const double resolution = master_grid.getResolution();
  const double origin_x = master_grid.getOriginX();
  const double origin_y = master_grid.getOriginY();
  const std::size_t size_x = master_grid.getSizeInCellsX();
  // Columns [first, last) of row j whose centre is in the zone, within [low, high].
  const auto inside = [&](int j, int low, int high) {
      std::pair<int, int> columns{high, high};
      if (const auto span = placed_->row_span(origin_y + (j + 0.5) * resolution)) {
        columns.first =
          clamp_column(std::ceil((span->first - origin_x) / resolution - 0.5), low, high);
        columns.second = clamp_column(
          std::floor((span->second - origin_x) / resolution - 0.5) + 1.0, columns.first, high);
      }
      return columns;
    };
  const auto soften = [this](unsigned char * begin, unsigned char * end) {
      for (unsigned char * cost = begin; cost != end; ++cost) {
        if (*cost != nav2_costmap_2d::NO_INFORMATION) {
          *cost = std::max(*cost, cost_while_outside_);
        }
      }
    };
  const auto block = [](unsigned char * begin, unsigned char * end) {
      std::replace_if(
        begin, end, [](unsigned char cost) {return cost != nav2_costmap_2d::LETHAL_OBSTACLE;},
        nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    };
  for (int j = min_j; j < max_j; ++j) {
    unsigned char * row = master_grid.getCharMap() + static_cast<std::size_t>(j) * size_x;
    if (!strict_) {
      const auto [first, last] = inside(j, min_i, max_i);
      soften(row + min_i, row + first);
      soften(row + last, row + max_i);
      continue;
    }
    // The band: the zone grown by LETHAL_BAND cells in rows and columns.
    int band_first = max_i;
    int band_last = min_i;
    for (int k = j - LETHAL_BAND; k <= j + LETHAL_BAND; ++k) {
      const auto [first, last] = inside(k, min_i - LETHAL_BAND, max_i + LETHAL_BAND);
      if (first < last) {
        band_first = std::min(band_first, std::max(min_i, first - LETHAL_BAND));
        band_last = std::max(band_last, std::min(max_i, last + LETHAL_BAND));
      }
    }
    band_last = std::max(band_first, band_last);
    const auto [first, last] = inside(j, band_first, band_last);
    block(row + min_i, row + band_first);
    std::fill(row + band_first, row + first, nav2_costmap_2d::LETHAL_OBSTACLE);
    std::fill(row + last, row + band_last, nav2_costmap_2d::LETHAL_OBSTACLE);
    block(row + band_last, row + max_i);
  }
}
}  // namespace go2_nav

PLUGINLIB_EXPORT_CLASS(go2_nav::GeofenceLayer, nav2_costmap_2d::Layer)

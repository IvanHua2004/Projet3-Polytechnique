// Copyright 2026 INF3995-102
// The operator's safety zone (R.F.19) as plane geometry, free of ROS.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace go2_nav
{
// How far past its own radius a robot outside the zone is sent into it (m): the 0.25
// xy_goal_tolerance it may stop short by, plus 0.1.
inline constexpr double ENTRY_DEPTH_PAST_RADIUS = 0.35;
// Between two robots' entry points, beyond their two bodies (m).
inline constexpr double ENTRY_CLEARANCE_MARGIN = 0.5;

// How deep into the zone a robot of this radius outside it is sent (m).
inline constexpr double entry_depth(double robot_radius)
{
  return robot_radius + ENTRY_DEPTH_PAST_RADIUS;
}

struct ZonePoint
{
  double x;
  double y;
};

// A convex polygon, its vertices counter-clockwise.
class Geofence
{
public:
  // Nothing, with the reason in why, unless the vertices make a convex polygon with an area.
  static std::optional<Geofence> from(
    const std::vector<ZonePoint> & vertices, std::string * why = nullptr);

  const std::vector<ZonePoint> & vertices() const {return vertices_;}
  double area() const;

  // Distance to the nearest edge's line, negative outside.
  double depth(const ZonePoint & point) const;
  bool contains(const ZonePoint & point, double margin = 0.0) const;
  // The zone with every edge moved margin inwards; nothing if no area is left.
  std::optional<Geofence> shrunk(double margin) const;
  bool fits(double margin) const;
  // The point of the zone shrunk by margin nearest point; nothing if that zone is empty.
  std::optional<ZonePoint> entry_point(const ZonePoint & point, double margin) const;
  // The same, but at least clearance from every point taken; the nearest point if none is free.
  std::optional<ZonePoint> entry_point(
    const ZonePoint & point, double margin, const std::vector<ZonePoint> & taken,
    double clearance) const;
  bool within(const Geofence & other) const;
  // The x interval the zone covers on the horizontal line at y.
  std::optional<std::pair<double, double>> row_span(double y) const;

private:
  // Inward unit normal and offset: normal . point + offset is the distance to the edge's line.
  struct Edge
  {
    double nx;
    double ny;
    double offset;

    double distance(const ZonePoint & point) const {return nx * point.x + ny * point.y + offset;}
  };

  explicit Geofence(std::vector<ZonePoint> vertices);
  // The point of the zone nearest point: point itself if inside.
  ZonePoint nearest_point(const ZonePoint & point) const;

  std::vector<ZonePoint> vertices_;
  std::vector<Edge> edges_;
};

struct NamedPoint
{
  std::string name;
  ZonePoint point;
};

// Where robot me walks into the zone when the others may too, worked out alike by each robot:
// in the order of their names, each takes the point nearest it that keeps clearance from the
// points taken and from the robots already inside (body_margin deep). Names, not distances, set
// the order, so two robots reading each other's positions a moment apart still agree on it.
std::optional<ZonePoint> shared_entry_point(
  const Geofence & zone, std::vector<NamedPoint> robots, const std::string & me,
  double body_margin, double depth, double clearance);
// The same for robots of robot_radius: each sent entry_depth(robot_radius) in, its entry
// 2 robot_radius + ENTRY_CLEARANCE_MARGIN from the others.
std::optional<ZonePoint> shared_entry_point(
  const Geofence & zone, std::vector<NamedPoint> robots, const std::string & me,
  double robot_radius);
}  // namespace go2_nav

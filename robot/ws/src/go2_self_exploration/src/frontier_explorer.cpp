// Copyright 2026 INF3995-102
#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>
#include <vector>

#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_self_exploration/robot_utils.hpp"

namespace go2_self_exploration
{
bool FrontierExplorer::isFrontierCell(
  const nav_msgs::msg::OccupancyGrid & map,
  robot_utils::Point2D point) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const int column = static_cast<int>(point.x);
  const int row = static_cast<int>(point.y);

  if (column < 0 || column >= width || row < 0 || row >= height) {
    return false;
  }

  const int index = row * width + column;
  if (!robot_utils::isFree(map.data[index])) {
    return false;
  }

  for (const auto & direction : robot_utils::directions) {
    const robot_utils::Point2D offset = robot_utils::coordinateFromDirection(direction);
    const int neighbor_column = column + static_cast<int>(offset.x);
    const int neighbor_row = row + static_cast<int>(offset.y);
    if (neighbor_column < 0 || neighbor_column >= width || neighbor_row < 0 ||
      neighbor_row >= height)
    {
      continue;
    }

    const int neighbor_index = neighbor_row * width + neighbor_column;
    if (robot_utils::isUnknown(map.data[neighbor_index])) {
      return true;
    }
  }

  return false;
}

std::vector<robot_utils::Point2D> FrontierExplorer::findFrontierCells(
  const nav_msgs::msg::OccupancyGrid & map) const
{
  std::vector<robot_utils::Point2D> frontier_cells;
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);

  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const robot_utils::Point2D cell{static_cast<double>(column), static_cast<double>(row)};
      if (isFrontierCell(map, cell)) {
        frontier_cells.push_back(cell);
      }
    }
  }

  return frontier_cells;
}

robot_utils::Point2D FrontierExplorer::calculateCentroid(
  const std::vector<robot_utils::Point2D> & points) const
{
  double sum_x = 0.0;
  double sum_y = 0.0;

  if (points.empty()) {
    return robot_utils::Point2D{sum_x, sum_y};
  }

  for (const auto & point : points) {
    sum_x += point.x;
    sum_y += point.y;
  }

  return robot_utils::Point2D{sum_x / points.size(), sum_y / points.size()};
}

std::vector<robot_utils::FrontierCluster> FrontierExplorer::clusterFrontiers(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<robot_utils::Point2D> & frontier_cells) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);

  std::vector<bool> is_frontier(static_cast<std::size_t>(width * height), false);
  for (const auto & cell : frontier_cells) {
    const int column = static_cast<int>(cell.x);
    const int row = static_cast<int>(cell.y);
    is_frontier[row * width + column] = true;
  }

  std::vector<bool> visited(static_cast<std::size_t>(width * height), false);
  std::vector<robot_utils::FrontierCluster> clusters;

  for (const auto & start : frontier_cells) {
    const int start_column = static_cast<int>(start.x);
    const int start_row = static_cast<int>(start.y);
    const int start_index = start_row * width + start_column;

    if (visited[start_index]) {
      continue;
    }

    robot_utils::FrontierCluster cluster;
    std::vector<robot_utils::Point2D> queue;
    queue.push_back(start);
    visited[start_index] = true;

    while (!queue.empty()) {
      const robot_utils::Point2D current = queue.back();
      queue.pop_back();
      cluster.cells.push_back(current);

      const int column = static_cast<int>(current.x);
      const int row = static_cast<int>(current.y);
      for (const auto & direction : robot_utils::directions) {
        const robot_utils::Point2D offset = robot_utils::coordinateFromDirection(direction);
        const int neighbor_column = column + static_cast<int>(offset.x);
        const int neighbor_row = row + static_cast<int>(offset.y);
        if (neighbor_row < 0 || neighbor_row >= height || neighbor_column < 0 ||
          neighbor_column >= width)
        {
          continue;
        }

        const int neighbor_index = neighbor_row * width + neighbor_column;
        if (!is_frontier[neighbor_index] || visited[neighbor_index]) {
          continue;
        }

        visited[neighbor_index] = true;
        queue.push_back(robot_utils::Point2D{
            static_cast<double>(neighbor_column),
            static_cast<double>(neighbor_row)});
      }
    }

    if (cluster.cells.size() < MIN_FRONTIER_CLUSTER_SIZE) {
      continue;
    }

    cluster.centroid = calculateCentroid(cluster.cells);
    clusters.push_back(cluster);
  }

  return clusters;
}

robot_utils::Point2D FrontierExplorer::cellToWorld(
  const nav_msgs::msg::OccupancyGrid & map,
  robot_utils::Point2D cell) const
{
  const double cell_size = map.info.resolution;
  const double x = map.info.origin.position.x + cell.x * cell_size + cell_size / 2.0;
  const double y = map.info.origin.position.y + cell.y * cell_size + cell_size / 2.0;

  return robot_utils::Point2D{x, y};
}

std::optional<robot_utils::Point2D> FrontierExplorer::findValidGoalCell(
  const nav_msgs::msg::OccupancyGrid & map,
  const robot_utils::Point2D & centroid) const
{
  const int center_column = static_cast<int>(std::round(centroid.x));
  const int center_row = static_cast<int>(std::round(centroid.y));

  for (int radius = 0; radius <= GOAL_SEARCH_RADIUS; ++radius) {
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != radius) {
          continue;
        }

        const int column = center_column + dx;
        const int row = center_row + dy;
        if (column < 0 || column >= static_cast<int>(map.info.width) ||
          row < 0 || row >= static_cast<int>(map.info.height))
        {
          continue;
        }

        const std::size_t index =
          static_cast<std::size_t>(row) * map.info.width + static_cast<std::size_t>(column);
        if (map.data[index] == static_cast<int>(robot_utils::CaseStatus::Free)) {
          return robot_utils::Point2D{static_cast<double>(column), static_cast<double>(row)};
        }
      }
    }
  }

  return std::nullopt;
}

bool FrontierExplorer::isPastDrop(
  const robot_utils::Point2D & position, const std::vector<Drop> & drops)
{
  return std::any_of(
    drops.begin(), drops.end(),
    [&](const Drop & drop) {
      const double dx = position.x - drop.edge.x;
      const double dy = position.y - drop.edge.y;
      return std::hypot(dx, dy) < DROP_REACH && dx * drop.over.x + dy * drop.over.y > 0.0;
    });
}

bool FrontierExplorer::isNearAny(
  const robot_utils::Point2D & point,
  const std::vector<robot_utils::Point2D> & centers,
  double radius)
{
  return std::any_of(
    centers.begin(), centers.end(),
    [&](const robot_utils::Point2D & center) {
      const double dx = point.x - center.x;
      const double dy = point.y - center.y;
      return (dx * dx + dy * dy) < (radius * radius);
    });
}

double FrontierExplorer::computeUtility(double distance, std::size_t cluster_size) const
{
  // A large nearby cluster is highly desirable.
  // A small distant cluster is less desirable.
  return static_cast<double>(cluster_size) / (distance + K_EPSILON);
}

std::vector<bool> FrontierExplorer::reachableCells(
  const nav_msgs::msg::OccupancyGrid & map,
  const robot_utils::Point2D & robot_position,
  const std::optional<go2_nav::Geofence> & zone) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const double resolution = map.info.resolution;
  const int robot_column =
    static_cast<int>(std::floor((robot_position.x - map.info.origin.position.x) / resolution));
  const int robot_row =
    static_cast<int>(std::floor((robot_position.y - map.info.origin.position.y) / resolution));
  if (width <= 0 || height <= 0 || resolution <= 0.0 || robot_column < 0 ||
    robot_column >= width || robot_row < 0 || robot_row >= height)
  {
    return {};
  }

  // Where the robot cannot stand: anything not known free, and anything
  // within ROBOT_RADIUS of a multi-cell obstacle (isolated 1-cell speckles
  // are SLAM/lidar noise and would otherwise seal 1.4 m corridors).
  auto has_obstacle_neighbor = [&](int column, int row) {
      for (const auto & direction : robot_utils::directions) {
        const robot_utils::Point2D offset = robot_utils::coordinateFromDirection(direction);
        const int c = column + static_cast<int>(offset.x);
        const int r = row + static_cast<int>(offset.y);
        if (c >= 0 && c < width && r >= 0 && r < height &&
          robot_utils::isObstacle(map.data[r * width + c]))
        {
          return true;
        }
      }
      return false;
    };

  const int radius = static_cast<int>(std::ceil(ROBOT_RADIUS / resolution));
  std::vector<bool> blocked(static_cast<std::size_t>(width * height), false);
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const int index = row * width + column;
      if (!robot_utils::isFree(map.data[index])) {
        blocked[index] = true;
      }
      if (!robot_utils::isObstacle(map.data[index]) || !has_obstacle_neighbor(column, row)) {
        continue;
      }
      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          const int c = column + dx;
          const int r = row + dy;
          if (dx * dx + dy * dy <= radius * radius && c >= 0 && c < width && r >= 0 &&
            r < height)
          {
            blocked[r * width + c] = true;
          }
        }
      }
    }
  }

  // Nav2 plans no path out of the safety zone: neither does this flood.
  if (zone) {
    std::vector<bool> inside(blocked.size(), true);
    keepInsideZone(map, *zone, ROBOT_RADIUS, inside);
    for (std::size_t index = 0; index < blocked.size(); ++index) {
      blocked[index] = blocked[index] || !inside[index];
    }
  }

  // Start from every cell the robot could stand on within two radii of it:
  // its own cell is often unknown, under the lidar, or just inside a margin.
  std::vector<bool> reached(static_cast<std::size_t>(width * height), false);
  std::vector<int> queue;
  const int seed_radius = 2 * radius;
  for (int dy = -seed_radius; dy <= seed_radius; ++dy) {
    for (int dx = -seed_radius; dx <= seed_radius; ++dx) {
      const int c = robot_column + dx;
      const int r = robot_row + dy;
      if (dx * dx + dy * dy > seed_radius * seed_radius || c < 0 || c >= width || r < 0 ||
        r >= height)
      {
        continue;
      }
      const int index = r * width + c;
      if (!blocked[index]) {
        reached[index] = true;
        queue.push_back(index);
      }
    }
  }
  if (queue.empty()) {
    return {};
  }
  for (std::size_t next = 0; next < queue.size(); ++next) {
    const int column = queue[next] % width;
    const int row = queue[next] / width;
    for (const auto & direction : robot_utils::directions) {
      const robot_utils::Point2D offset = robot_utils::coordinateFromDirection(direction);
      const int c = column + static_cast<int>(offset.x);
      const int r = row + static_cast<int>(offset.y);
      if (c < 0 || c >= width || r < 0 || r >= height) {
        continue;
      }
      const int index = r * width + c;
      if (!blocked[index] && !reached[index]) {
        reached[index] = true;
        queue.push_back(index);
      }
    }
  }
  return reached;
}

std::vector<bool> FrontierExplorer::openCells(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<bool> & reachable) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  std::vector<bool> open = reachable;
  std::vector<int> queue;
  for (int index = 0; index < width * height; ++index) {
    if (open[index]) {
      queue.push_back(index);
    }
  }
  for (std::size_t next = 0; next < queue.size(); ++next) {
    const int column = queue[next] % width;
    const int row = queue[next] / width;
    const int neighbors[4][2] = {
      {column + 1, row}, {column - 1, row}, {column, row + 1}, {column, row - 1}};
    for (const auto & neighbor : neighbors) {
      if (neighbor[0] < 0 || neighbor[0] >= width || neighbor[1] < 0 || neighbor[1] >= height) {
        continue;
      }
      const int index = neighbor[1] * width + neighbor[0];
      if (!open[index] && robot_utils::isFree(map.data[index])) {
        open[index] = true;
        queue.push_back(index);
      }
    }
  }
  return open;
}

std::optional<robot_utils::Point2D> FrontierExplorer::findReachableGoalCell(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<bool> & reachable,
  const robot_utils::Point2D & centroid) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const int radius = static_cast<int>(std::ceil(GOAL_REACH_RADIUS / map.info.resolution));
  const int center_column = static_cast<int>(std::round(centroid.x));
  const int center_row = static_cast<int>(std::round(centroid.y));

  std::optional<robot_utils::Point2D> best;
  int best_distance_squared = std::numeric_limits<int>::max();
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const int column = center_column + dx;
      const int row = center_row + dy;
      const int distance_squared = dx * dx + dy * dy;
      if (distance_squared > radius * radius || distance_squared >= best_distance_squared ||
        column < 0 || column >= width || row < 0 || row >= height ||
        !reachable[static_cast<std::size_t>(row * width + column)])
      {
        continue;
      }
      best_distance_squared = distance_squared;
      best = robot_utils::Point2D{static_cast<double>(column), static_cast<double>(row)};
    }
  }
  return best;
}

robot_utils::Point2D FrontierExplorer::fallbackGoalCell(
  const nav_msgs::msg::OccupancyGrid & map,
  const robot_utils::FrontierCluster & cluster) const
{
  const auto valid_cell = findValidGoalCell(map, cluster.centroid);
  if (valid_cell.has_value()) {
    return *valid_cell;
  }
  return nearestCellToCentroid(cluster);
}

robot_utils::Point2D FrontierExplorer::nearestCellToCentroid(
  const robot_utils::FrontierCluster & cluster) const
{
  robot_utils::Point2D nearest = cluster.cells.front();
  double best_distance_squared = std::numeric_limits<double>::max();
  for (const auto & cell : cluster.cells) {
    const double dx = cell.x - cluster.centroid.x;
    const double dy = cell.y - cluster.centroid.y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared < best_distance_squared) {
      best_distance_squared = distance_squared;
      nearest = cell;
    }
  }
  return nearest;
}

void FrontierExplorer::keepInsideZone(
  const nav_msgs::msg::OccupancyGrid & map, const go2_nav::Geofence & zone, double margin,
  std::vector<bool> & cells)
{
  const auto inner = zone.shrunk(margin);
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const double resolution = map.info.resolution;
  const double origin_x = map.info.origin.position.x;
  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
    cells.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
  {
    return;
  }
  const auto to_column = [&](double column) {
      return static_cast<int>(std::clamp(column, 0.0, static_cast<double>(width)));
    };
  for (int row = 0; row < height; ++row) {
    // Cells whose centre is inside, [first, last), keep their value.
    int first = width;
    int last = width;
    const auto span = inner ?
      inner->row_span(map.info.origin.position.y + (row + 0.5) * resolution) : std::nullopt;
    if (span) {
      first = to_column(std::ceil((span->first - origin_x) / resolution - 0.5));
      last = std::max(first, to_column(std::floor((span->second - origin_x) / resolution + 0.5)));
    }
    const auto begin = cells.begin() + static_cast<std::ptrdiff_t>(row) * width;
    std::fill(begin, begin + first, false);
    std::fill(begin + last, begin + width, false);
  }
}

FrontierExplorer::Coverage FrontierExplorer::coverage(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::optional<go2_nav::Geofence> & zone,
  const std::vector<robot_utils::Point2D> & reached_goals) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const double resolution = map.info.resolution;
  const auto size = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  Coverage result;
  if (width <= 0 || height <= 0 || resolution <= 0.0 || map.data.size() < size) {
    return result;
  }
  std::vector<bool> counted(size, true);
  if (zone) {
    keepInsideZone(map, *zone, 0.0, counted);
  }

  const auto leak_cells = static_cast<std::size_t>(std::lround(LEAK_WIDTH / resolution));
  const double cell_area = resolution * resolution;
  // Which pocket last counted a free cell on its border, so that each counts once.
  std::vector<int> bordered_by(size, -1);
  // Which pocket last measured the opening a border cell belongs to.
  std::vector<int> measured_by(size, -1);
  std::vector<bool> visited(size, false);
  std::vector<int> queue;
  std::vector<int> border;
  std::vector<int> opening;
  int pocket = 0;
  for (std::size_t start = 0; start < size; ++start) {
    if (!counted[start]) {
      continue;
    }
    if (!robot_utils::isUnknown(map.data[start])) {
      ++result.known_cells;
      continue;
    }
    if (visited[start]) {
      continue;
    }
    std::size_t cells = 0;
    std::size_t occupied_border = 0;
    border.clear();
    bool on_edge = false;
    queue.assign(1, static_cast<int>(start));
    visited[start] = true;
    for (std::size_t next = 0; next < queue.size(); ++next) {
      ++cells;
      const int column = queue[next] % width;
      const int row = queue[next] / width;
      const int neighbors[4][2] = {
        {column + 1, row}, {column - 1, row}, {column, row + 1}, {column, row - 1}};
      for (const auto & neighbor : neighbors) {
        if (neighbor[0] < 0 || neighbor[0] >= width || neighbor[1] < 0 || neighbor[1] >= height) {
          on_edge = true;
          continue;
        }
        const int index = neighbor[1] * width + neighbor[0];
        const auto value = map.data[index];
        if (robot_utils::isUnknown(value)) {
          // The zone's boundary closes the pocket like a wall nobody needs to see.
          if (counted[index] && !visited[index]) {
            visited[index] = true;
            queue.push_back(index);
          }
        } else if (robot_utils::isFree(value)) {
          if (bordered_by[index] != pocket) {
            bordered_by[index] = pocket;
            border.push_back(index);
          }
        } else {
          ++occupied_border;
        }
      }
    }

    // A wall seen through many pinholes has a long free border but no opening wider than one:
    // its inside stays a leak even where it joins the unknown outside the map's outer walls.
    // An opening is a run of border cells touching, diagonals included. The part of one a robot
    // has already reached is no way in either: had it been one, the robot would have seen
    // through. Only that part: a goal reached at the mouth of a corridor 4 m long says nothing
    // about the rest of it, which once closed the whole corridor and stopped the fleet.
    bool open = false;
    for (const int seed : border) {
      if (measured_by[seed] == pocket) {
        continue;
      }
      measured_by[seed] = pocket;
      opening.assign(1, seed);
      for (std::size_t next = 0; next < opening.size(); ++next) {
        const int column = opening[next] % width;
        const int row = opening[next] / width;
        for (int other_row = std::max(row - 1, 0); other_row <= std::min(row + 1, height - 1);
          ++other_row)
        {
          for (int other_column = std::max(column - 1, 0);
            other_column <= std::min(column + 1, width - 1); ++other_column)
          {
            const int index = other_row * width + other_column;
            if (bordered_by[index] == pocket && measured_by[index] != pocket) {
              measured_by[index] = pocket;
              opening.push_back(index);
            }
          }
        }
      }
      if (!open && opening.size() > leak_cells) {
        const auto unreached = std::count_if(
          opening.begin(), opening.end(), [&](const int index) {
            const robot_utils::Point2D cell{
              static_cast<double>(index % width), static_cast<double>(index / width)};
            return !isNearAny(cellToWorld(map, cell), reached_goals, VISITED_GOAL_RADIUS);
          });
        open = static_cast<std::size_t>(unreached) > leak_cells;
      }
    }
    ++pocket;

    const std::size_t free_border = border.size();
    const bool shadow = static_cast<double>(cells) * cell_area < SMALL_POCKET_AREA;
    const bool walled = static_cast<double>(free_border) <
      WALLED_FREE_SHARE * static_cast<double>(free_border + occupied_border);
    if (open && (on_edge || (!shadow && !walled))) {
      result.unexplored_cells += cells;
    }
  }
  return result;
}

std::optional<geometry_msgs::msg::PoseStamped> FrontierExplorer::findNextGoal(
  const nav_msgs::msg::OccupancyGrid & map,
  const robot_utils::Point2D & robot_position,
  const std::vector<robot_utils::Point2D> & banned_goals,
  const std::vector<robot_utils::Point2D> & other_robot_goals,
  const std::vector<Drop> & drops,
  const std::vector<robot_utils::Point2D> & visited_goals,
  const std::optional<go2_nav::Geofence> & zone) const
{
  const auto frontier_cells = findFrontierCells(map);
  if (frontier_cells.empty()) {
    return std::nullopt;
  }

  const auto clusters = clusterFrontiers(map, frontier_cells);
  if (clusters.empty()) {
    return std::nullopt;
  }

  // Empty for a robot off the map; frontiers are then chosen as before.
  std::vector<bool> reachable = reachableCells(map, robot_position, zone);
  const std::vector<bool> open = reachable.empty() ? reachable : openCells(map, reachable);
  if (zone && !reachable.empty()) {
    keepInsideZone(map, *zone, ROBOT_RADIUS + ZONE_GOAL_MARGIN, reachable);
  }
  auto is_open = [&](const robot_utils::Point2D & cell) {
      return open[static_cast<int>(cell.y) * static_cast<int>(map.info.width) +
               static_cast<int>(cell.x)];
    };
  auto in_zone = [&](const robot_utils::Point2D & cell, double margin) {
      const auto position = cellToWorld(map, cell);
      return zone->contains({position.x, position.y}, margin);
    };
  auto is_banned = [&](const robot_utils::Point2D & position) {
      return std::any_of(
        banned_goals.begin(), banned_goals.end(),
        [&](const robot_utils::Point2D & banned) {
          const double dx = position.x - banned.x;
          const double dy = position.y - banned.y;
          return (dx * dx + dy * dy) < (NODE_BAN_RADIUS * NODE_BAN_RADIUS);
        });
    };

  std::optional<robot_utils::Point2D> best_goal_cell;
  double best_utility = -1.0;

  for (const auto & cluster : clusters) {
    // With a zone, only the part of the frontier inside it.
    robot_utils::FrontierCluster inside{{}, cluster.centroid};
    if (zone) {
      std::copy_if(
        cluster.cells.begin(), cluster.cells.end(), std::back_inserter(inside.cells),
        [&](const robot_utils::Point2D & cell) {return in_zone(cell, 0.0);});
      if (inside.cells.empty()) {
        continue;
      }
      inside.centroid = calculateCentroid(inside.cells);
    }
    const robot_utils::FrontierCluster & target = zone ? inside : cluster;
    // Aimed at, and measured from, a point on the frontier rather than its
    // centroid: after the first scan in the open, the frontier wraps round
    // the robot and is speckled with the lidar's gaps, so its centroid, and
    // its cells nearest it, are where the robot already stands.
    robot_utils::FrontierCluster far_enough{{}, target.centroid};
    std::copy_if(
      target.cells.begin(), target.cells.end(), std::back_inserter(far_enough.cells),
      [&](const robot_utils::Point2D & cell) {
        const auto position = cellToWorld(map, cell);
        const double distance =
        std::hypot(position.x - robot_position.x, position.y - robot_position.y);
        return distance >= MIN_FRONTIER_DISTANCE;
      });
    if (far_enough.cells.empty()) {
      continue;
    }
    const robot_utils::Point2D frontier_point = nearestCellToCentroid(far_enough);

    std::optional<robot_utils::Point2D> goal_cell;
    if (reachable.empty()) {
      goal_cell = fallbackGoalCell(map, target);
    } else if (std::any_of(target.cells.begin(), target.cells.end(), is_open)) {
      goal_cell = findReachableGoalCell(map, reachable, frontier_point);
      if (!goal_cell) {
        // The point nearest the centroid of a curved/elongated frontier can be
        // > GOAL_REACH_RADIUS from reachable cells even when its open cells
        // are right next to them.
        robot_utils::FrontierCluster open_cells{{}, target.centroid};
        std::copy_if(
          far_enough.cells.begin(), far_enough.cells.end(),
          std::back_inserter(open_cells.cells), is_open);
        if (!open_cells.cells.empty()) {
          goal_cell = findReachableGoalCell(map, reachable, nearestCellToCentroid(open_cells));
        }
      }
    }
    if (!goal_cell) {
      continue;  // nowhere the robot can stand near it
    }
    if (zone && !in_zone(*goal_cell, ROBOT_RADIUS + ZONE_GOAL_MARGIN)) {
      continue;
    }

    // The node bans the goal it sent, which can lie up to GOAL_REACH_RADIUS
    // from the frontier; either one matching sets the frontier aside.
    const auto cluster_world_position = cellToWorld(map, frontier_point);
    if (is_banned(cluster_world_position) || is_banned(cellToWorld(map, *goal_cell))) {
      continue;
    }
    if (isPastDrop(cluster_world_position, drops) ||
      isPastDrop(cellToWorld(map, *goal_cell), drops))
    {
      continue;
    }

    if (isNearAny(cellToWorld(map, *goal_cell), visited_goals, VISITED_GOAL_RADIUS)) {
      continue;
    }

    if (isNearAny(cluster_world_position, other_robot_goals, OTHER_ROBOT_GOAL_RADIUS)) {
      continue;
    }

    const double dx = cluster_world_position.x - robot_position.x;
    const double dy = cluster_world_position.y - robot_position.y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    const double utility = computeUtility(distance, target.cells.size());
    if (utility > best_utility) {
      best_utility = utility;
      best_goal_cell = goal_cell;
    }
  }

  if (!best_goal_cell) {
    return std::nullopt;
  }

  const auto goal_position = cellToWorld(map, *best_goal_cell);
  const double goal_yaw = std::atan2(goal_position.y - robot_position.y,
    goal_position.x - robot_position.x);

  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = map.header.frame_id;
  goal.pose.position.x = goal_position.x;
  goal.pose.position.y = goal_position.y;
  goal.pose.position.z = 0.0;
  goal.pose.orientation.x = 0.0;
  goal.pose.orientation.y = 0.0;
  goal.pose.orientation.z = std::sin(goal_yaw / 2.0);
  goal.pose.orientation.w = std::cos(goal_yaw / 2.0);

  return goal;
}

}  // namespace go2_self_exploration

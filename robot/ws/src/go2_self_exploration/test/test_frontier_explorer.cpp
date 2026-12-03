// Copyright 2026 INF3995-102
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "go2_self_exploration/frontier_explorer.hpp"
#include "go2_self_exploration/robot_utils.hpp"

using go2_self_exploration::FrontierExplorer;
using robot_utils::CaseStatus;
using robot_utils::Point2D;

nav_msgs::msg::OccupancyGrid createTestMap()
{
  nav_msgs::msg::OccupancyGrid map;

  map.info.width = 5;
  map.info.height = 4;
  map.info.resolution = 0.05;

  map.info.origin.position.x = 0.0;
  map.info.origin.position.y = 0.0;

  map.data = {
    0, 0, 0, -1, -1,
    0, 0, 0, -1, -1,
    0, 0, 0, 0, -1,
    100, 0, 0, 0, -1
  };

  return map;
}

TEST(FrontierExplorerTest, DetectsFrontierCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  EXPECT_TRUE(explorer.isFrontierCell(map, Point2D{.x = 3, .y = 2}));
}

TEST(FrontierExplorerTest, DetectsNonFrontierCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 1, .y = 1}));
}

TEST(FrontierExplorerTest, RejectsCellsOutsideMap)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = -1.0, .y = 0.0}));
  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 5.0, .y = 0.0}));
  EXPECT_FALSE(explorer.isFrontierCell(map, Point2D{.x = 0.0, .y = 4.0}));
}

TEST(FrontierExplorerTest, FindsFrontierCells)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);

  EXPECT_FALSE(frontier_cells.empty());
}

TEST(FrontierExplorerTest, CalculatesCentroid)
{
  FrontierExplorer explorer;
  const std::vector<Point2D> points = {
    {0.0, 0.0},
    {2.0, 0.0},
    {0.0, 2.0},
    {2.0, 2.0}
  };

  const Point2D centroid = explorer.calculateCentroid(points);
  EXPECT_DOUBLE_EQ(centroid.x, 1.0);
  EXPECT_DOUBLE_EQ(centroid.y, 1.0);
}

TEST(FrontierExplorerTest, CalculatesEmptyCentroidAtOrigin)
{
  FrontierExplorer explorer;

  const Point2D centroid = explorer.calculateCentroid({});

  EXPECT_DOUBLE_EQ(centroid.x, 0.0);
  EXPECT_DOUBLE_EQ(centroid.y, 0.0);
}

TEST(FrontierExplorerTest, ConvertsGridCellToWorldCoordinates)
{
  FrontierExplorer explorer;
  auto map = createTestMap();
  map.info.origin.position.x = -1.0;
  map.info.origin.position.y = 2.0;

  const Point2D world = explorer.cellToWorld(map, Point2D{.x = 2.0, .y = 3.0});

  EXPECT_NEAR(world.x, -0.875, 1e-8);
  EXPECT_NEAR(world.y, 2.175, 1e-8);
}

TEST(FrontierExplorerTest, FindsNearestValidGoalCell)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal_cell = explorer.findValidGoalCell(map, Point2D{.x = 2.0, .y = 2.0});

  ASSERT_TRUE(goal_cell.has_value());
  EXPECT_EQ(goal_cell->x, 2.0);
  EXPECT_EQ(goal_cell->y, 2.0);
}

TEST(FrontierExplorerTest, ReturnsNoGoalWhenMapHasNoFrontier)
{
  FrontierExplorer explorer;
  auto map = createTestMap();
  std::fill(map.data.begin(), map.data.end(), static_cast<int>(CaseStatus::Free));

  const auto goal = explorer.findNextGoal(map, Point2D{.x = 1.0, .y = 1.0});

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, GroupsFrontiersIntoClusters)
{
  FrontierExplorer explorer;

  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);
  const auto clusters = explorer.clusterFrontiers(map, frontier_cells);

  EXPECT_FALSE(clusters.empty());
}

TEST(FrontierExplorerTest, FindsNextGoal)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const Point2D robot_position{.x = 1.0, .y = 1.0};

  const auto goal = explorer.findNextGoal(map, robot_position);
  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->header.frame_id, map.header.frame_id);
  EXPECT_NE(goal->pose.position.x, robot_position.x);
  EXPECT_NE(goal->pose.position.y, robot_position.y);

  const double expected_yaw = std::atan2(
    goal->pose.position.y - robot_position.y,
    goal->pose.position.x - robot_position.x);
  EXPECT_DOUBLE_EQ(goal->pose.orientation.z, std::sin(expected_yaw / 2.0));
  EXPECT_DOUBLE_EQ(goal->pose.orientation.w, std::cos(expected_yaw / 2.0));
}

TEST(FrontierExplorerTest, BannedGoalsAreExcluded)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();
  const auto frontier_cells = explorer.findFrontierCells(map);
  std::vector<Point2D> banned_goals;
  banned_goals.reserve(frontier_cells.size());

  for (const auto & frontier_cell : frontier_cells) {
    banned_goals.push_back(explorer.cellToWorld(map, frontier_cell));
  }

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, banned_goals);

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, FrontiersNearAnotherRobotGoalAreExcluded)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, {}, {Point2D{.x = 0.1, .y = 0.1}});

  EXPECT_FALSE(goal.has_value());
}

TEST(FrontierExplorerTest, AnotherRobotGoalFarAwayIsIgnored)
{
  FrontierExplorer explorer;
  const auto map = createTestMap();

  const auto goal = explorer.findNextGoal(
    map, Point2D{.x = 1.0, .y = 1.0}, {}, {Point2D{.x = 10.0, .y = 10.0}});

  EXPECT_TRUE(goal.has_value());
}

TEST(FrontierExplorerTest, DetectsPointNearACenter)
{
  const std::vector<Point2D> centers = {{0.0, 0.0}, {5.0, 5.0}};

  EXPECT_TRUE(FrontierExplorer::isNearAny(Point2D{.x = 4.0, .y = 5.0}, centers, 2.0));
  EXPECT_FALSE(FrontierExplorer::isNearAny(Point2D{.x = 2.5, .y = 2.5}, centers, 2.0));
  EXPECT_FALSE(FrontierExplorer::isNearAny(Point2D{.x = 0.0, .y = 0.0}, {}, 2.0));
}

namespace
{
constexpr int ROOM_WIDTH = 60;
constexpr int ROOM_HEIGHT = 40;

// A 3 x 2 m walled room at 0.05 m, both halves known free, with a small
// unknown patch in the left half and a large one in the right. With
// split, a wall down x = 1.5 m cuts the right half off.
nav_msgs::msg::OccupancyGrid splitRoom(bool split)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = ROOM_WIDTH;
  map.info.height = ROOM_HEIGHT;
  map.info.resolution = 0.05;
  map.data.assign(ROOM_WIDTH * ROOM_HEIGHT, 0);
  auto set = [&](int column, int row, int value) {map.data[row * ROOM_WIDTH + column] = value;};
  for (int row = 0; row < ROOM_HEIGHT; ++row) {
    for (int column = 0; column < ROOM_WIDTH; ++column) {
      const bool border = column == 0 || row == 0 || column == ROOM_WIDTH - 1 ||
        row == ROOM_HEIGHT - 1;
      if (border || (split && column == 30)) {
        set(column, row, 100);
      } else if (column >= 2 && column <= 6 && row >= 30 && row <= 36) {
        set(column, row, -1);
      } else if (column >= 40 && column <= 57 && row >= 2 && row <= 37) {
        set(column, row, -1);
      }
    }
  }
  return map;
}

// Metres from (x, y) to the nearest obstacle cell's centre.
double clearance(const nav_msgs::msg::OccupancyGrid & map, double x, double y)
{
  double nearest = 1e9;
  for (int row = 0; row < ROOM_HEIGHT; ++row) {
    for (int column = 0; column < ROOM_WIDTH; ++column) {
      if (map.data[row * ROOM_WIDTH + column] == 100) {
        nearest = std::min(
          nearest, std::hypot(x - (column + 0.5) * 0.05, y - (row + 0.5) * 0.05));
      }
    }
  }
  return nearest;
}
}  // namespace

TEST(FrontierExplorerTest, SkipsAFrontierBehindAWall)
{
  FrontierExplorer explorer;
  const Point2D robot_position{.x = 0.5, .y = 0.5};
  // Open, the large frontier on the right is the more useful one.
  const auto open = explorer.findNextGoal(splitRoom(false), robot_position);
  ASSERT_TRUE(open.has_value());
  EXPECT_GT(open->pose.position.x, 1.5);
  // Walled off, the robot cannot get there; the left one is all that is left.
  const auto split = explorer.findNextGoal(splitRoom(true), robot_position);
  ASSERT_TRUE(split.has_value());
  EXPECT_LT(split->pose.position.x, 1.5);
}

TEST(FrontierExplorerTest, AimsAtACellTheRobotCanStandOn)
{
  FrontierExplorer explorer;
  for (const bool split : {false, true}) {
    const auto map = splitRoom(split);
    const auto goal = explorer.findNextGoal(map, Point2D{.x = 0.5, .y = 0.5});
    ASSERT_TRUE(goal.has_value());
    EXPECT_GT(clearance(map, goal->pose.position.x, goal->pose.position.y), 0.35);
  }
}

TEST(FrontierExplorerTest, NoReachabilityForARobotOffTheMap)
{
  FrontierExplorer explorer;
  EXPECT_TRUE(explorer.reachableCells(createTestMap(), Point2D{.x = 1.0, .y = 1.0}).empty());
  EXPECT_FALSE(explorer.reachableCells(splitRoom(true), Point2D{.x = 0.5, .y = 0.5}).empty());
}

// The floor below a ledge, seen from above: past the edge, within reach.
TEST(FrontierExplorerTest, APositionPastADropIsRecognised)
{
  using go2_self_exploration::FrontierExplorer;
  // Stopped facing +x at an edge at x = 68.8.
  const std::vector<FrontierExplorer::Drop> drops{{{68.8, 0.0}, {1.0, 0.0}}};
  EXPECT_TRUE(FrontierExplorer::isPastDrop({72.5, -1.3}, drops));
  EXPECT_TRUE(FrontierExplorer::isPastDrop({69.0, 0.9}, drops));
  // On the robot's side of the edge, and far beyond it.
  EXPECT_FALSE(FrontierExplorer::isPastDrop({66.0, 0.0}, drops));
  EXPECT_FALSE(FrontierExplorer::isPastDrop({80.0, 0.0}, drops));
  EXPECT_FALSE(FrontierExplorer::isPastDrop({72.5, -1.3}, {}));
}

// Standing there did not clear it; standing there again will not.
TEST(FrontierExplorerTest, SkipsAFrontierWhoseGoalWasAlreadyReached)
{
  FrontierExplorer explorer;
  const auto map = splitRoom(false);
  const Point2D robot_position{.x = 0.5, .y = 0.5};
  const auto first = explorer.findNextGoal(map, robot_position);
  ASSERT_TRUE(first.has_value());
  const Point2D reached{.x = first->pose.position.x, .y = first->pose.position.y};
  const auto second = explorer.findNextGoal(map, robot_position, {}, {}, {}, {reached});
  if (second.has_value()) {
    EXPECT_GT(
      std::hypot(second->pose.position.x - reached.x, second->pose.position.y - reached.y),
      FrontierExplorer::VISITED_GOAL_RADIUS);
  }
}

// Lidar rays slip through a wall and leave free cells against the unknown
// behind it, a few centimetres from where the robot can stand.
TEST(FrontierExplorerTest, SkipsAFrontierSeenThroughAWall)
{
  FrontierExplorer explorer;
  auto map = splitRoom(true);
  for (int row = 1; row < ROOM_HEIGHT - 1; ++row) {
    for (int column = 1; column < ROOM_WIDTH - 1; ++column) {
      if (column < 30) {
        map.data[row * ROOM_WIDTH + column] = 0;
      } else if (column >= 33) {
        map.data[row * ROOM_WIDTH + column] = -1;
      }
    }
  }
  EXPECT_FALSE(explorer.findNextGoal(map, Point2D{.x = 0.5, .y = 0.5}).has_value());
}

namespace
{
go2_nav::Geofence zoneOf(double min_x, double min_y, double max_x, double max_y)
{
  const auto zone = go2_nav::Geofence::from(
    {{min_x, min_y}, {max_x, min_y}, {max_x, max_y}, {min_x, max_y}});
  EXPECT_TRUE(zone.has_value());
  return *zone;
}

constexpr double ZONE_GOAL_DEPTH =
  FrontierExplorer::ROBOT_RADIUS + FrontierExplorer::ZONE_GOAL_MARGIN;
}  // namespace

// Only the room's left half is the robot's: the large frontier on the right
// is out of bounds, however useful.
TEST(FrontierExplorerTest, KeepsGoalsInsideTheSafetyZone)
{
  FrontierExplorer explorer;
  const auto zone = zoneOf(0.0, 0.0, 1.5, 2.0);
  const auto goal = explorer.findNextGoal(
    splitRoom(false), Point2D{.x = 0.5, .y = 0.5}, {}, {}, {}, {}, zone);
  ASSERT_TRUE(goal.has_value());
  EXPECT_LT(goal->pose.position.x, 1.5);
  EXPECT_TRUE(zone.contains({goal->pose.position.x, goal->pose.position.y}, ZONE_GOAL_DEPTH));
}

TEST(FrontierExplorerTest, FindsNoGoalWhenEveryFrontierIsOutsideTheZone)
{
  FrontierExplorer explorer;
  EXPECT_FALSE(
    explorer.findNextGoal(
      splitRoom(false), Point2D{.x = 0.5, .y = 0.5}, {}, {}, {}, {},
      zoneOf(0.0, 0.0, 1.2, 1.2)).has_value());
}

// The zone's line cuts the large frontier: its part inside is still explored,
// from where the robot's body fits inside the zone.
TEST(FrontierExplorerTest, AimsAtThePartOfAFrontierInsideTheZone)
{
  FrontierExplorer explorer;
  const auto zone = zoneOf(0.0, 0.0, 2.4, 2.0);
  const auto goal = explorer.findNextGoal(
    splitRoom(false), Point2D{.x = 0.5, .y = 0.5}, {}, {}, {}, {}, zone);
  ASSERT_TRUE(goal.has_value());
  EXPECT_GT(goal->pose.position.x, 1.0);
  EXPECT_TRUE(zone.contains({goal->pose.position.x, goal->pose.position.y}, ZONE_GOAL_DEPTH));
}

// Row by row, the same cells as testing each one.
TEST(FrontierExplorerTest, KeepsTheCellsWhereTheBodyFitsInsideTheZone)
{
  FrontierExplorer explorer;
  const auto map = splitRoom(false);
  const auto zone = go2_nav::Geofence::from({{1.5, 0.1}, {2.8, 1.0}, {1.5, 1.9}, {0.2, 1.0}});
  ASSERT_TRUE(zone.has_value());
  std::vector<bool> cells(map.data.size(), true);
  FrontierExplorer::keepInsideZone(map, *zone, ZONE_GOAL_DEPTH, cells);
  int kept = 0;
  for (int row = 0; row < ROOM_HEIGHT; ++row) {
    for (int column = 0; column < ROOM_WIDTH; ++column) {
      const auto world = explorer.cellToWorld(
        map, Point2D{.x = static_cast<double>(column), .y = static_cast<double>(row)});
      const bool inside = zone->contains({world.x, world.y}, ZONE_GOAL_DEPTH);
      EXPECT_EQ(cells[row * ROOM_WIDTH + column], inside) << column << ", " << row;
      kept += inside;
    }
  }
  EXPECT_GT(kept, 0);
}

// The right half is reachable only through a door outside the zone: Nav2 would not go there.
TEST(FrontierExplorerTest, DoesNotReachThroughOutsideTheZone)
{
  FrontierExplorer explorer;
  auto map = splitRoom(true);
  for (int row = 22; row <= 37; ++row) {
    map.data[row * ROOM_WIDTH + 30] = 0;
  }
  const Point2D robot_position{.x = 0.5, .y = 0.5};
  const auto through_the_door = explorer.findNextGoal(map, robot_position);
  ASSERT_TRUE(through_the_door.has_value());
  EXPECT_GT(through_the_door->pose.position.x, 1.5);

  const auto goal = explorer.findNextGoal(
    map, robot_position, {}, {}, {}, {}, zoneOf(-0.5, -0.5, 3.5, 1.2));
  EXPECT_TRUE(!goal.has_value() || goal->pose.position.x < 1.5);
}

// The first scan in the open: a free disc round the robot, unknown all round
// it, so one frontier whose centroid is the robot's own position. The lidar
// sees nothing under the robot, and its gaps leave unknown specks across the
// disc, each with frontier cells round it, right next to the robot too.
TEST(FrontierExplorerTest, FindsAGoalOnAFrontierRoundTheRobot)
{
  constexpr int SIDE = 80;
  constexpr double RESOLUTION = 0.05;
  constexpr double DISC_RADIUS = 1.2;
  constexpr double BLIND_RADIUS = 0.3;
  constexpr int SPECK_SPACING = 7;
  const Point2D robot_position{.x = SIDE * RESOLUTION / 2.0, .y = SIDE * RESOLUTION / 2.0};
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = SIDE;
  map.info.height = SIDE;
  map.info.resolution = RESOLUTION;
  map.data.assign(SIDE * SIDE, -1);
  for (int row = 0; row < SIDE; ++row) {
    for (int column = 0; column < SIDE; ++column) {
      const double distance = std::hypot(
        (column + 0.5) * RESOLUTION - robot_position.x,
        (row + 0.5) * RESOLUTION - robot_position.y);
      const bool speck = column % SPECK_SPACING == 0 && row % SPECK_SPACING == 0;
      if (distance >= BLIND_RADIUS && distance < DISC_RADIUS && !speck) {
        map.data[row * SIDE + column] = 0;
      }
    }
  }

  FrontierExplorer explorer;
  const auto goal = explorer.findNextGoal(map, robot_position);
  ASSERT_TRUE(goal.has_value());
  // Somewhere towards the frontier, not where the robot already stands.
  EXPECT_GT(
    std::hypot(goal->pose.position.x - robot_position.x, goal->pose.position.y - robot_position.y),
    FrontierExplorer::ROBOT_RADIUS);
}

TEST(FrontierExplorerTest, IsolatedSpecklesDoNotBlockReachableFrontier)
{
  constexpr int FIRST_SPECKLE_ROW = 5;
  constexpr int SPECKLE_ROW_STEP = 10;
  constexpr int SPECKLE_COLUMN = 25;
  constexpr int OCCUPIED_CELL = 100;

  FrontierExplorer explorer;
  auto map = splitRoom(false);
  // Line of isolated 1-cell speckles across column 25 (every 10 rows = 0.5 m apart,
  // narrower than 2 * ROBOT_RADIUS = 0.70 m if inflated, but passable noise).
  for (int row = FIRST_SPECKLE_ROW; row < ROOM_HEIGHT - 1; row += SPECKLE_ROW_STEP) {
    map.data[row * ROOM_WIDTH + SPECKLE_COLUMN] = OCCUPIED_CELL;
  }
  const auto goal = explorer.findNextGoal(map, Point2D{.x = 0.5, .y = 0.5});
  ASSERT_TRUE(goal.has_value());
  EXPECT_GT(goal->pose.position.x, 1.5);
}

namespace
{
// A square room of side cells, all seen free, 5 cm a cell.
nav_msgs::msg::OccupancyGrid seenRoom(int side)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = static_cast<uint32_t>(side);
  map.info.height = static_cast<uint32_t>(side);
  map.info.resolution = 0.05F;
  map.data.assign(static_cast<std::size_t>(side * side), static_cast<int8_t>(CaseStatus::Free));
  return map;
}

// Sets the cells from (first_column, first_row) to (last_column, last_row) included.
void fill(
  nav_msgs::msg::OccupancyGrid & map, int first_column, int first_row, int last_column,
  int last_row, CaseStatus value)
{
  for (int row = first_row; row <= last_row; ++row) {
    for (int column = first_column; column <= last_column; ++column) {
      map.data[static_cast<std::size_t>(row) * map.info.width + column] =
        static_cast<int8_t>(value);
    }
  }
}
}  // namespace

TEST(FrontierExplorerTest, AFullySeenMapIsExplored)
{
  FrontierExplorer explorer;
  const auto coverage = explorer.coverage(seenRoom(40));
  EXPECT_TRUE(coverage.complete());
  EXPECT_DOUBLE_EQ(coverage.ratio(), 1.0);
}

TEST(FrontierExplorerTest, AnUnseenMapIsNotExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(40);
  fill(map, 0, 0, 39, 39, CaseStatus::Unknown);
  EXPECT_FALSE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, TheInsideOfAWallSeenThroughAGapIsExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(60);
  // A 2 m by 0.5 m wall, its inside never seen but through a two-cell gap.
  fill(map, 10, 20, 49, 29, CaseStatus::Obstacle);
  fill(map, 11, 21, 48, 28, CaseStatus::Unknown);
  fill(map, 20, 20, 21, 20, CaseStatus::Free);
  EXPECT_TRUE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, TheInsideOfAWallReachingTheMapsEdgeSeenThroughPinholesIsExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(60);
  // A wall running into the outer wall on the map's edge, its inside joining the unknown
  // past it: 18 one-cell leaks, together wider than a leak, each far narrower.
  fill(map, 10, 20, 59, 29, CaseStatus::Obstacle);
  fill(map, 11, 21, 59, 28, CaseStatus::Unknown);
  for (int column = 15; column <= 55; column += 5) {
    fill(map, column, 20, column, 20, CaseStatus::Free);
    fill(map, column, 29, column, 29, CaseStatus::Free);
  }
  EXPECT_TRUE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, AnObstacleWalledAllRoundButATenthIsExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(80);
  // A 2 m crate whose inside is seen through a 0.6 m gap, wider than a leak, narrower than
  // the robot: 12 of its 152 border cells are free.
  fill(map, 20, 20, 59, 59, CaseStatus::Obstacle);
  fill(map, 21, 21, 58, 58, CaseStatus::Unknown);
  fill(map, 30, 20, 41, 20, CaseStatus::Free);
  EXPECT_TRUE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, AnObstacleWhoseOpenFaceARobotReachedIsExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(60);
  // A 1 m crate whose left face the map drew free: 0.9 m open, wider than a leak, with
  // nothing past it to see.
  fill(map, 20, 20, 39, 39, CaseStatus::Obstacle);
  fill(map, 21, 21, 38, 38, CaseStatus::Unknown);
  fill(map, 20, 21, 20, 38, CaseStatus::Free);
  EXPECT_FALSE(explorer.coverage(map).complete());
  // A goal reached far from the face says nothing about it.
  EXPECT_FALSE(explorer.coverage(map, std::nullopt, {Point2D{.x = 2.5, .y = 2.5}}).complete());
  // A robot stood 0.3 m from the face and still could not see in.
  EXPECT_TRUE(explorer.coverage(map, std::nullopt, {Point2D{.x = 0.7, .y = 1.5}}).complete());
}

// A goal reached at the mouth of a corridor once closed the whole corridor and stopped the fleet.
TEST(FrontierExplorerTest, ACorridorWhoseMouthARobotReachedIsNotExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(100);
  // A corridor going on past the map's edge, open along its 5 m.
  fill(map, 0, 0, 19, 99, CaseStatus::Unknown);
  EXPECT_FALSE(explorer.coverage(map, std::nullopt, {Point2D{.x = 1.3, .y = 0.3}}).complete());
  // Goals reached all along it, and still nothing seen past it.
  std::vector<Point2D> along;
  for (double y = 0.5; y < 5.0; y += 1.0) {
    along.push_back(Point2D{.x = 1.3, .y = y});
  }
  EXPECT_TRUE(explorer.coverage(map, std::nullopt, along).complete());
}

TEST(FrontierExplorerTest, TheSmallShadowOfAnObstacleIsExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(40);
  // 0.3 m by 0.3 m never seen, open on every side.
  fill(map, 15, 15, 20, 20, CaseStatus::Unknown);
  EXPECT_TRUE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, ALargeUnseenAreaIsNotExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(60);
  // A 1.5 m square room behind a doorway, walls and all unseen.
  fill(map, 15, 15, 44, 44, CaseStatus::Unknown);
  const auto coverage = explorer.coverage(map);
  EXPECT_FALSE(coverage.complete());
  EXPECT_EQ(coverage.unexplored_cells, 900u);
}

TEST(FrontierExplorerTest, ASmallPocketOnTheMapsEdgeIsNotExplored)
{
  FrontierExplorer explorer;
  auto map = seenRoom(40);
  // The map stops where the lidar did: what is past its edge is not known to be small.
  fill(map, 0, 0, 19, 1, CaseStatus::Unknown);
  EXPECT_FALSE(explorer.coverage(map).complete());
}

TEST(FrontierExplorerTest, OnlyTheUnseenAreaInsideTheZoneCounts)
{
  FrontierExplorer explorer;
  auto map = seenRoom(60);
  fill(map, 15, 15, 44, 44, CaseStatus::Unknown);
  // x and y from 0 to 0.6 m: none of the unseen room.
  const auto zone = go2_nav::Geofence::from({{0.0, 0.0}, {0.6, 0.0}, {0.6, 0.6}, {0.0, 0.6}});
  ASSERT_TRUE(zone.has_value());
  EXPECT_TRUE(explorer.coverage(map, zone).complete());
  EXPECT_FALSE(explorer.coverage(map).complete());
}

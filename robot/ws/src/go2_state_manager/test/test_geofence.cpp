// Copyright 2026 INF3995-102
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "state_manager_fixture.hpp"

using namespace std::chrono_literals;

namespace
{
using go2_msgs::msg::RobotState;
using go2_msgs::msg::TrajectoryStatus;
using NavigateToPose = nav2_msgs::action::NavigateToPose;

constexpr double EPSILON = 1e-6;
constexpr double ENTRY_DEPTH = go2_nav::entry_depth(go2_state_manager::defaults::ROBOT_RADIUS);

geometry_msgs::msg::Point point(double x, double y)
{
  geometry_msgs::msg::Point result;
  result.x = x;
  result.y = y;
  return result;
}

std::vector<geometry_msgs::msg::Point> rectangle(
  double min_x, double min_y, double max_x, double max_y)
{
  return {point(min_x, min_y), point(max_x, min_y), point(max_x, max_y), point(min_x, max_y)};
}

class GeofenceTest : public StateManagerTest
{
protected:
  void SetUp() override
  {
    StateManagerTest::SetUp();
    // The base at the map's origin, as a configured home is.
    manager->home_tracker_.set_frame_id("map");
    manager->home_tracker_.set_home_position(0.0, 0.0);
    manager->home_tracker_.set_has_home_pose(true);
  }

  std::shared_ptr<go2_msgs::srv::SetGeofence::Response> set(
    const std::vector<geometry_msgs::msg::Point> & vertices, bool validate_only = false)
  {
    auto request = std::make_shared<go2_msgs::srv::SetGeofence::Request>();
    request->robot_id = "go2";
    request->vertices = vertices;
    request->validate_only = validate_only;
    auto response = std::make_shared<go2_msgs::srv::SetGeofence::Response>();
    manager->set_geofence_callback(request, response);
    return response;
  }

  std::string refusal(const std::vector<geometry_msgs::msg::Point> & vertices)
  {
    const auto response = set(vertices, true);
    EXPECT_FALSE(response->success);
    return response->message;
  }

  void place(const std::string & parent, const std::string & child, double x, double y)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.header.stamp = manager->now();
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.rotation.w = 1.0;
    // Not static: a static transform has no stamp, and a robot's pose that old is taken as gone.
    manager->base_->tf_buffer_->setTransform(transform, "test", false);
  }

  void place_robot(double x, double y)
  {
    place("map", "test_state_manager/base_footprint", x, y);
  }

  // A Nav2 that takes every goal and never finishes one.
  void serve_navigation()
  {
    navigation_server = rclcpp_action::create_server<NavigateToPose>(
      exploration_node, "navigate_to_pose",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>> goal) {
        goals.push_back(goal);
      });
    ASSERT_TRUE(manager->nav_client_->wait_for_action_server(5s));
  }

  // This robot's own map: from x = 0 to length, y = -2 to 2, every cell free.
  void own_map(double length)
  {
    auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    map->header.frame_id = "test_own_map";
    map->info.resolution = 0.1F;
    map->info.width = static_cast<uint32_t>(std::lround(length / 0.1));
    map->info.height = 40;
    map->info.origin.position.y = -2.0;
    map->data.assign(static_cast<size_t>(map->info.width) * map->info.height, 0);
    manager->geofence_->own_map_ = map;
    place("map", "test_own_map", 0.0, 0.0);
  }

  geometry_msgs::msg::Point last_goal()
  {
    spin_nodes();
    EXPECT_FALSE(goals.empty());
    return goals.empty() ? geometry_msgs::msg::Point() :
           goals.back()->get_goal()->pose.pose.position;
  }

  rclcpp_action::Server<NavigateToPose>::SharedPtr navigation_server;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>> goals;
};
}  // namespace

TEST_F(GeofenceTest, ServiceExposedForRobotId)
{
  ASSERT_NE(manager->set_geofence_service_, nullptr);
  EXPECT_STREQ(manager->set_geofence_service_->get_service_name(), "/go2/set_geofence");
}

TEST_F(GeofenceTest, RefusesZonesTheRobotCannotTake)
{
  EXPECT_EQ(
    refusal(rectangle(-1.0, -1.0, 0.5, 0.5)),
    "La zone doit couvrir au moins 4,00 m², et non 2,25 m²");
  EXPECT_EQ(
    refusal(rectangle(-1.0, -0.6, 3.0, 0.6)),
    "La zone est trop étroite pour le robot : il faut plus de 1,40 m entre deux côtés opposés");
  EXPECT_EQ(
    refusal({point(-1, -1), point(3, -1), point(3, 0), point(1, 0), point(1, 3), point(-1, 3)}),
    "La zone doit être convexe");
  EXPECT_EQ(refusal({point(0, 0), point(1, 1)}), "La zone doit avoir au moins 3 sommets");

  manager->geofence_policy_.set_operating_area(
    go2_nav::Geofence::from({{-5, -5}, {5, -5}, {5, 5}, {-5, 5}}));
  EXPECT_EQ(
    refusal(rectangle(-1.0, -1.0, 6.0, 1.0)), "La zone doit tenir dans l'aire d'opération");
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
}

TEST_F(GeofenceTest, TakesAZoneAwayFromItsBase)
{
  EXPECT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0), true)->success);
  manager->home_tracker_.set_has_home_pose(false);
  EXPECT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0), true)->success);
}

TEST_F(GeofenceTest, ClearsGeofenceOnReturnHome)
{
  std::vector<geometry_msgs::msg::PolygonStamped> zones;
  auto subscription = exploration_node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "geofence", rclcpp::QoS(1).reliable().transient_local(),
    [&zones](const geometry_msgs::msg::PolygonStamped & zone) {zones.push_back(zone);});
  place_robot(0.0, 0.0);
  place_robot(-2.0, 0.0);
  ASSERT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0))->success);
  ASSERT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_machine_.state_, RobotState::RETURNING);
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
  EXPECT_FALSE(manager->return_home_->arrived());
  spin_nodes();
  ASSERT_FALSE(zones.empty());
  EXPECT_TRUE(zones.back().polygon.points.empty());

  const auto refused = set(rectangle(3.0, -1.0, 6.0, 1.0));
  EXPECT_FALSE(refused->success);
  EXPECT_EQ(
    refused->message, "La zone de sécurité est indisponible pendant le retour à la base");
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
  EXPECT_TRUE(set({})->success);

  manager->return_home_->complete();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
}

TEST_F(GeofenceTest, ClearsGeofenceEvenWhenBaseIsInsideTheZone)
{
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  ASSERT_TRUE(manager->return_home());
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
}

TEST_F(GeofenceTest, ValidateOnlyAppliesNothing)
{
  const auto response = set(rectangle(-1.0, -1.0, 2.0, 1.0), true);
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, "Ce robot accepte la zone");
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
}

TEST_F(GeofenceTest, SetsPublishesAndRemovesTheZone)
{
  std::vector<geometry_msgs::msg::PolygonStamped> zones;
  auto subscription = exploration_node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "geofence", rclcpp::QoS(1).reliable().transient_local(),
    [&zones](const geometry_msgs::msg::PolygonStamped & zone) {zones.push_back(zone);});

  const auto response = set(rectangle(-1.0, -1.0, 2.0, 1.0));
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, "Zone de sécurité appliquée");
  ASSERT_TRUE(manager->geofence_policy_.zone().has_value());
  EXPECT_NEAR(manager->geofence_policy_.zone()->area(), 6.0, EPSILON);
  EXPECT_TRUE(manager->geofence_policy_.reentry_pending());
  spin_nodes();
  ASSERT_FALSE(zones.empty());
  EXPECT_EQ(zones.back().header.frame_id, "map");
  EXPECT_EQ(zones.back().polygon.points.size(), 4U);

  const auto removed = set({});
  EXPECT_TRUE(removed->success);
  EXPECT_EQ(removed->message, "Zone de sécurité retirée");
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
  spin_nodes();
  EXPECT_TRUE(zones.back().polygon.points.empty());
}

TEST_F(GeofenceTest, RefusesWaypointsTheBodyWouldNotFitAt)
{
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 2.0, 1.0))->success);
  EXPECT_EQ(
    manager->trajectory_refusal({point(0.5, 0.0), point(10.0, 10.0)}),
    "Le point 2 est hors de la zone de sécurité");
  EXPECT_EQ(
    manager->trajectory_refusal({point(1.9, 0.0)}), "Le point 1 est hors de la zone de sécurité");
  EXPECT_EQ(manager->trajectory_refusal({point(1.5, 0.5)}), "Nav2 n'est pas disponible");
}

TEST_F(GeofenceTest, ANewZoneBlocksATrajectoryLeavingIt)
{
  manager->trajectory_->waypoints_ = {point(1.0, 0.0), point(5.0, 0.0)};
  manager->trajectory_->index_ = 0;
  manager->trajectory_->status_ = TrajectoryStatus::RUNNING;
  manager->state_machine_.transition_to(RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::BLOCKED);
  EXPECT_EQ(manager->trajectory_->message_, "Le point 2 est hors de la nouvelle zone de sécurité");
}

TEST_F(GeofenceTest, AnIdleRobotOutsideWalksIn)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);

  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_TRUE(manager->geofence_policy_.entering());
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
  EXPECT_EQ(manager->trajectory_->message_, "Entrée dans la zone de sécurité");
  ASSERT_EQ(manager->trajectory_->waypoints_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_->waypoints_[0].x, 3.0 - ENTRY_DEPTH, EPSILON);
  EXPECT_NEAR(manager->trajectory_->waypoints_[0].y, 0.0, EPSILON);

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->message_, "Dans la zone de sécurité");
  EXPECT_FALSE(manager->geofence_policy_.entering());
}

TEST_F(GeofenceTest, ARobotInsideStaysPut)
{
  serve_navigation();
  place_robot(0.5, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
}

TEST_F(GeofenceTest, ARobotStoppedByTheOperatorStaysPut)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);

  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
}

TEST_F(GeofenceTest, WaitsForTheRobotsPosition)
{
  serve_navigation();
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_TRUE(manager->geofence_policy_.reentry_pending());
}

TEST_F(GeofenceTest, ANewZoneWhileEnteringSendsTheRobotAgain)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 4.0, 1.0))->success);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->message_, "La zone de sécurité a changé");
  EXPECT_TRUE(manager->geofence_policy_.reentry_pending());
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  ASSERT_EQ(manager->trajectory_->waypoints_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_->waypoints_[0].x, 4.0 - ENTRY_DEPTH, EPSILON);
}

TEST_F(GeofenceTest, AStartedMissionLeavesTheWayInToTheExplorer)
{
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_TRUE(manager->geofence_policy_.reentry_pending());
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::EXPLORING);
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
}

TEST_F(GeofenceTest, TheSameZoneSentAgainChangesNothing)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());

  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
}

TEST_F(GeofenceTest, ALowBatteryTurnsTheWalkInIntoAReturnHome)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  ASSERT_TRUE(manager->geofence_policy_.entering());

  std::vector<uint8_t> states;
  auto subscription = exploration_node->create_subscription<RobotState>(
    "state", 10, [&states](const RobotState & msg) {states.push_back(msg.state);});

  manager->base_->has_odom_ = true;
  manager->battery_monitor_.set_last_update(std::chrono::steady_clock::now());
  manager->battery_monitor_.set_percent(manager->battery_monitor_.low_threshold() - 1.0);
  manager->return_home_on_low_battery();
  spin_nodes();

  EXPECT_EQ(manager->state_machine_.state_, RobotState::RETURNING);
  EXPECT_FALSE(manager->geofence_policy_.entering());
  EXPECT_FALSE(manager->geofence_policy_.zone().has_value());
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
  EXPECT_TRUE(manager->battery_monitor_.return_sent());
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::CANCELED);
  EXPECT_EQ(manager->return_home_->send_sequence_, 2U);
  EXPECT_EQ(
    std::find(states.begin(), states.end(), RobotState::IDLE), states.end());
}

TEST_F(GeofenceTest, DoesNotWalkIntoZoneWhenBatteryIsAlreadyLow)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  manager->battery_monitor_.set_percent(manager->battery_monitor_.low_threshold());
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_FALSE(manager->geofence_policy_.entering());
}

TEST_F(GeofenceTest, RemovingTheZoneEndsTheWalkIn)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();

  ASSERT_TRUE(set({})->success);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->message_, "La zone de sécurité a été retirée");
  EXPECT_FALSE(manager->geofence_policy_.reentry_pending());
}

// Two robots outside: the one nearer the zone takes its nearest point, the other one keeps clear.
TEST_F(GeofenceTest, TwoRobotsWalkInToPointsApart)
{
  serve_navigation();
  place("map", "go2_2/base_footprint", 4.0, 0.0);
  place_robot(5.0, 0.1);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);

  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  ASSERT_EQ(manager->trajectory_->waypoints_.size(), 1U);
  const auto & target = manager->trajectory_->waypoints_[0];
  EXPECT_GE(std::hypot(target.x - (3.0 - ENTRY_DEPTH), target.y), 1.2 - 1e-6);
}

TEST_F(GeofenceTest, AWalkInMovesAsideForARobotThatSetsOffLater)
{
  serve_navigation();
  place_robot(5.0, 0.1);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->trajectory_->waypoints_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_->waypoints_[0].x, 3.0 - ENTRY_DEPTH, EPSILON);
  last_goal();
  const std::size_t sent = goals.size();

  // go2_2, first by name, sets off later and works its point out to be this robot's.
  place("map", "go2_2/base_footprint", 4.0, 0.0);
  place_robot(5.0, 0.1);
  manager->reaim_geofence_entry();

  const auto & target = manager->trajectory_->waypoints_[0];
  EXPECT_GE(std::hypot(target.x - (3.0 - ENTRY_DEPTH), target.y), 1.2 - 1e-6);
  EXPECT_NEAR(last_goal().x, target.x, EPSILON);
  EXPECT_NEAR(last_goal().y, target.y, EPSILON);
  EXPECT_EQ(goals.size(), sent + 1);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);

  // Nothing has moved since: no goal is sent again.
  place("map", "go2_2/base_footprint", 4.0, 0.0);
  place_robot(5.0, 0.1);
  manager->reaim_geofence_entry();
  spin_nodes();
  EXPECT_EQ(goals.size(), sent + 1);
}

TEST_F(GeofenceTest, AManualTrajectoryIsNotAimedAgain)
{
  serve_navigation();
  place_robot(1.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->geofence_policy_.set_reentry_pending(false);
  ASSERT_TRUE(manager->follow_trajectory({point(2.0, 0.0)}));
  place("map", "go2_2/base_footprint", 2.0, 0.0);
  place_robot(1.0, 0.0);

  manager->reaim_geofence_entry();

  EXPECT_NEAR(manager->trajectory_->waypoints_[0].x, 2.0, EPSILON);
}

TEST_F(GeofenceTest, AZoneOffTheRobotsMapIsWalkedToByItsEdge)
{
  serve_navigation();
  own_map(10.0);
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(27.0, -1.0, 33.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);

  // Nav2 plans on this map only: the entry, 17 m past its edge, would fail at once.
  const auto step = last_goal();
  EXPECT_NEAR(step.x, 9.95, EPSILON);
  EXPECT_TRUE(manager->trajectory_->is_step_);

  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);

  // Walking, the robot has mapped the way in.
  own_map(40.0);
  manager->trajectory_->send_goal();
  const auto entry = last_goal();
  EXPECT_NEAR(entry.x, 27.0 + ENTRY_DEPTH, EPSILON);
  EXPECT_FALSE(manager->trajectory_->is_step_);
}

TEST_F(GeofenceTest, AnEdgeReachedAgainWithoutGettingCloserBlocksTheWalk)
{
  serve_navigation();
  own_map(10.0);
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(27.0, -1.0, 33.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  last_goal();

  for (int reached = 0; reached <= manager->trajectory_->config_.step_limit; ++reached) {
    manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  }
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::BLOCKED);
  EXPECT_EQ(manager->trajectory_->message_, "La zone de sécurité est inaccessible");
}

TEST_F(GeofenceTest, AWaypointJustPastTheMapsEdgeIsReachedBesideIt)
{
  serve_navigation();
  own_map(10.0);
  place_robot(9.0, 0.0);
  ASSERT_TRUE(manager->follow_trajectory({point(9.8, 0.0)}));
  last_goal();
  ASSERT_TRUE(manager->trajectory_->is_step_);
  place_robot(9.6, 0.0);
  manager->trajectory_->result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_machine_.state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::SUCCEEDED);
}

TEST_F(GeofenceTest, AGoneRobotIsNotKeptClearOf)
{
  serve_navigation();
  geometry_msgs::msg::TransformStamped gone;
  gone.header.frame_id = "map";
  gone.header.stamp = manager->now() - rclcpp::Duration::from_seconds(60.0);
  gone.child_frame_id = "go2_2/base_footprint";
  gone.transform.translation.x = 2.3;
  gone.transform.rotation.w = 1.0;
  manager->base_->tf_buffer_->setTransform(gone, "test", false);
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->trajectory_->waypoints_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_->waypoints_[0].x, 3.0 - ENTRY_DEPTH, EPSILON);
}

TEST_F(GeofenceTest, AWalkInNav2RefusesBeforeItIsActiveIsTriedAgain)
{
  navigation_server = rclcpp_action::create_server<NavigateToPose>(
    exploration_node, "navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::REJECT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>>) {});
  ASSERT_TRUE(manager->nav_client_->wait_for_action_server(5s));
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  spin_nodes();
  EXPECT_EQ(manager->state_machine_.state_, RobotState::NAVIGATING);
  EXPECT_EQ(manager->trajectory_->status_, TrajectoryStatus::RUNNING);
  EXPECT_GE(manager->trajectory_->rejections_, 1);
}

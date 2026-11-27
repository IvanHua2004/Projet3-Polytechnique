// Copyright 2026 INF3995-102
#include <cmath>
#include <memory>
#include <string>
#include <vector>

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
using GoalHandleResult = go2_state_manager::GoalHandleNavigateToPose::WrappedResult;

constexpr double EPSILON = 1e-6;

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
    manager->home_frame_id_ = "map";
    manager->home_pose_.position.x = 0.0;
    manager->home_pose_.position.y = 0.0;
    manager->has_initial_pose_ = true;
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
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.rotation.w = 1.0;
    manager->tf_buffer_->setTransform(transform, "test", true);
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

  manager->operating_area_ = go2_nav::Geofence::from({{-5, -5}, {5, -5}, {5, 5}, {-5, 5}});
  EXPECT_EQ(
    refusal(rectangle(-1.0, -1.0, 6.0, 1.0)), "La zone doit tenir dans l'aire d'opération");
  EXPECT_FALSE(manager->geofence_.has_value());
}

TEST_F(GeofenceTest, TakesAZoneAwayFromItsBase)
{
  EXPECT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0), true)->success);
  manager->has_initial_pose_ = false;
  EXPECT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0), true)->success);
}

// RTH removes any active safety zone so the robot returns all the way home
// and the operator must define a new zone afterwards.
TEST_F(GeofenceTest, ClearsGeofenceOnReturnHome)
{
  ASSERT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0))->success);
  ASSERT_TRUE(manager->geofence_.has_value());
  ASSERT_TRUE(manager->return_home());
  EXPECT_EQ(manager->state_, RobotState::RETURNING);
  EXPECT_FALSE(manager->geofence_.has_value());
  EXPECT_FALSE(manager->rth_entry_.has_value());
  EXPECT_FALSE(manager->reentry_pending_);

  // A new zone set while returning still aims as far as the new zone allows.
  ASSERT_TRUE(set(rectangle(3.0, -1.0, 6.0, 1.0))->success);
  EXPECT_EQ(manager->state_, RobotState::RETURNING);
  ASSERT_TRUE(manager->rth_entry_.has_value());
  EXPECT_NEAR(manager->rth_entry_->x, 3.0 + go2_nav::GEOFENCE_ENTRY_DEPTH, EPSILON);

  // The zone removed: home again.
  ASSERT_TRUE(set({})->success);
  EXPECT_FALSE(manager->rth_entry_.has_value());
}

TEST_F(GeofenceTest, ClearsGeofenceEvenWhenBaseIsInsideTheZone)
{
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  ASSERT_TRUE(manager->return_home());
  EXPECT_FALSE(manager->geofence_.has_value());
  EXPECT_FALSE(manager->rth_entry_.has_value());
}

TEST_F(GeofenceTest, FindsABaseKeptInTheRobotsOwnMap)
{
  manager->home_frame_id_ = "go2/map";
  place("map", "go2/map", 2.5, 0.0);
  const auto base = manager->base_in_map();
  ASSERT_TRUE(base.has_value());
  EXPECT_NEAR(base->x, 2.5, EPSILON);
  EXPECT_NEAR(base->y, 0.0, EPSILON);
}

TEST_F(GeofenceTest, ValidateOnlyAppliesNothing)
{
  const auto response = set(rectangle(-1.0, -1.0, 2.0, 1.0), true);
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, "Ce robot accepte la zone");
  EXPECT_FALSE(manager->geofence_.has_value());
  EXPECT_FALSE(manager->reentry_pending_);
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
  ASSERT_TRUE(manager->geofence_.has_value());
  EXPECT_NEAR(manager->geofence_->area(), 6.0, EPSILON);
  EXPECT_TRUE(manager->reentry_pending_);
  spin_nodes();
  ASSERT_FALSE(zones.empty());
  EXPECT_EQ(zones.back().header.frame_id, "map");
  EXPECT_EQ(zones.back().polygon.points.size(), 4U);

  const auto removed = set({});
  EXPECT_TRUE(removed->success);
  EXPECT_EQ(removed->message, "Zone de sécurité retirée");
  EXPECT_FALSE(manager->geofence_.has_value());
  EXPECT_FALSE(manager->reentry_pending_);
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
  manager->trajectory_ = {point(1.0, 0.0), point(5.0, 0.0)};
  manager->trajectory_index_ = 0;
  manager->trajectory_status_ = TrajectoryStatus::RUNNING;
  manager->transition_to(RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_status_, TrajectoryStatus::BLOCKED);
  EXPECT_EQ(manager->trajectory_message_, "Le point 2 est hors de la nouvelle zone de sécurité");
}

TEST_F(GeofenceTest, AnIdleRobotOutsideWalksIn)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);

  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_, RobotState::NAVIGATING);
  EXPECT_TRUE(manager->entering_geofence_);
  EXPECT_FALSE(manager->reentry_pending_);
  EXPECT_EQ(manager->trajectory_message_, "Entrée dans la zone de sécurité");
  ASSERT_EQ(manager->trajectory_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_[0].x, 3.0 - go2_nav::GEOFENCE_ENTRY_DEPTH, EPSILON);
  EXPECT_NEAR(manager->trajectory_[0].y, 0.0, EPSILON);

  manager->trajectory_result(rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_message_, "Dans la zone de sécurité");
  EXPECT_FALSE(manager->entering_geofence_);
}

TEST_F(GeofenceTest, ARobotInsideStaysPut)
{
  serve_navigation();
  place_robot(0.5, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_FALSE(manager->reentry_pending_);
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
  EXPECT_EQ(manager->state_, RobotState::IDLE);
}

TEST_F(GeofenceTest, WaitsForTheRobotsPosition)
{
  serve_navigation();
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_TRUE(manager->reentry_pending_);
}

TEST_F(GeofenceTest, ANewZoneWhileEnteringSendsTheRobotAgain)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_, RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 4.0, 1.0))->success);
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_message_, "La zone de sécurité a changé");
  EXPECT_TRUE(manager->reentry_pending_);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_, RobotState::NAVIGATING);
  ASSERT_EQ(manager->trajectory_.size(), 1U);
  EXPECT_NEAR(manager->trajectory_[0].x, 4.0 - go2_nav::GEOFENCE_ENTRY_DEPTH, EPSILON);
}

TEST_F(GeofenceTest, AStartedMissionLeavesTheWayInToTheExplorer)
{
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  ASSERT_TRUE(manager->start_mission("frontier_exploration"));
  EXPECT_TRUE(manager->reentry_pending_);
  spin_nodes();
  EXPECT_EQ(manager->state_, RobotState::EXPLORING);
  EXPECT_FALSE(manager->reentry_pending_);
}

TEST_F(GeofenceTest, TheSameZoneSentAgainChangesNothing)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_, RobotState::NAVIGATING);

  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  EXPECT_EQ(manager->state_, RobotState::NAVIGATING);
  EXPECT_FALSE(manager->reentry_pending_);

  auto request = std::make_shared<go2_msgs::srv::StopMission::Request>();
  auto response = std::make_shared<go2_msgs::srv::StopMission::Response>();
  manager->stop_mission_callback(request, response);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  EXPECT_EQ(manager->state_, RobotState::IDLE);
}

TEST_F(GeofenceTest, ALowBatteryDoesNotTurnTheWalkInIntoAReturnHome)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();
  manager->battery_percent_ = manager->low_battery_threshold_ - 1.0;
  manager->return_home_on_low_battery();
  EXPECT_EQ(manager->state_, RobotState::NAVIGATING);
}

TEST_F(GeofenceTest, RemovingTheZoneEndsTheWalkIn)
{
  serve_navigation();
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->enter_geofence_if_outside();

  ASSERT_TRUE(set({})->success);
  EXPECT_EQ(manager->state_, RobotState::IDLE);
  EXPECT_EQ(manager->trajectory_message_, "La zone de sécurité a été retirée");
  EXPECT_FALSE(manager->reentry_pending_);
}

TEST_F(GeofenceTest, TurnsABaseKeptInARotatedMap)
{
  manager->home_frame_id_ = "go2/map";
  manager->home_pose_.position.x = 1.0;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "go2/map";
  transform.transform.translation.x = 2.0;
  transform.transform.rotation.z = std::sin(M_PI / 4.0);
  transform.transform.rotation.w = std::cos(M_PI / 4.0);
  manager->tf_buffer_->setTransform(transform, "test", true);

  const auto base = manager->base_in_map();
  ASSERT_TRUE(base.has_value());
  EXPECT_NEAR(base->x, 2.0, EPSILON);
  EXPECT_NEAR(base->y, 1.0, EPSILON);
}

TEST_F(GeofenceTest, ArrivesOnlyWithItsBodyInsideTheZone)
{
  ASSERT_TRUE(manager->return_home());
  ASSERT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0))->success);
  place_robot(2.0, 0.0);
  EXPECT_FALSE(manager->rth_arrived());
  place_robot(2.6, 0.0);
  EXPECT_TRUE(manager->rth_arrived());
}

TEST_F(GeofenceTest, AnUnknownDistanceIsSaidSo)
{
  ASSERT_TRUE(manager->return_home());
  ASSERT_TRUE(set(rectangle(2.0, -1.0, 5.0, 1.0))->success);
  GoalHandleResult result;
  result.code = rclcpp_action::ResultCode::CANCELED;
  manager->rth_result_callback(result);
  EXPECT_EQ(manager->state_, RobotState::ERROR);
  EXPECT_NE(manager->error_reason_.find("distance inconnue"), std::string::npos)
    << manager->error_reason_;
}

TEST_F(GeofenceTest, AimsInsideTheZoneWithoutTheBasesPosition)
{
  manager->home_frame_id_ = "go2/map";
  place_robot(5.0, 0.0);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);
  manager->aim_return_home();
  ASSERT_TRUE(manager->rth_entry_.has_value());
  EXPECT_NEAR(manager->rth_entry_->x, 3.0 - go2_nav::GEOFENCE_ENTRY_DEPTH, EPSILON);
}

// Two robots outside: the one nearer the zone takes its nearest point, the other one keeps clear.
TEST_F(GeofenceTest, TwoRobotsWalkInToPointsApart)
{
  serve_navigation();
  place("map", "go2_2/base_footprint", 4.0, 0.0);
  place_robot(5.0, 0.1);
  ASSERT_TRUE(set(rectangle(-1.0, -1.0, 3.0, 1.0))->success);

  manager->enter_geofence_if_outside();
  ASSERT_EQ(manager->state_, RobotState::NAVIGATING);
  ASSERT_EQ(manager->trajectory_.size(), 1U);
  const auto & target = manager->trajectory_[0];
  EXPECT_GE(std::hypot(target.x - (3.0 - go2_nav::GEOFENCE_ENTRY_DEPTH), target.y), 1.2 - 1e-6);
}

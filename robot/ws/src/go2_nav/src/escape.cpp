// Copyright 2026 INF3995-102
//
// The escape recovery, for a robot whose centre has ended up within
// robot_radius of an obstacle: it drives the robot out, slowly, one of the
// ways escape_plan.hpp allows from the local and global costmaps.

#include <cmath>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_behaviors/timed_behavior.hpp>
#include <nav2_costmap_2d/costmap_subscriber.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>

#include "go2_nav/escape_plan.hpp"

namespace go2_nav
{
namespace
{
// The parameters' defaults, as nav2_params.yaml sets them.
constexpr double CLEARANCE = 0.45;
constexpr double TURN_RATE = 0.2;
constexpr double LATERAL_SPEED = 0.04;
constexpr double FLOOR = 0.05;
// The Go2's body, 0.70 x 0.31 m, in Nav2's footprint format.
constexpr char FOOTPRINT[] = "[[0.35, 0.155], [0.35, -0.155], [-0.35, -0.155], [-0.35, 0.155]]";

// Metres around the robot searched for obstacles.
constexpr double REACH = 1.0;
// A way that has not moved the robot HELD_DISTANCE in HELD seconds is held.
constexpr double HELD = 2.0;
constexpr double HELD_DISTANCE = 0.02;

// The views' costmaps locked, local then global: the subscribers apply
// costmap updates from another thread.
class Locked
{
public:
  explicit Locked(const std::vector<View> & views)
  {
    for (const View & view : views) {
      locks_.emplace_back(*view.costmap->getMutex());
    }
  }

private:
  std::vector<std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>> locks_;
};
}  // namespace

using nav2_behaviors::ResultStatus;
using nav2_behaviors::Status;

class Escape : public nav2_behaviors::TimedBehavior<nav2_msgs::action::BackUp>
{
  using Action = nav2_msgs::action::BackUp;

public:
  ResultStatus onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    distance_ = std::fabs(command->target.x);
    speed_ = std::fabs(command->speed);
    if (distance_ <= 0.0 || speed_ <= 0.0) {
      RCLCPP_ERROR(logger_, "escape needs a positive backup_dist and backup_speed");
      return ResultStatus{Status::FAILED, Action::Result::INVALID_INPUT};
    }
    allowance_ = command->time_allowance;
    end_time_ = clock_->now() + allowance_;

    std::vector<View> views;
    if (!look(views)) {
      return ResultStatus{Status::FAILED, Action::Result::TF_ERROR};
    }
    bool needed;
    {
      const Locked locked(views);
      from_ = clearance(views, REACH);
      needed = inscribed(views);
    }
    if (!needed) {
      RCLCPP_INFO(
        logger_, "No escape needed, %.2f m from the nearest obstacle and not inscribed", from_);
      return ResultStatus{Status::FAILED, Action::Result::NONE};
    }
    if (!plan(views, from_)) {
      RCLCPP_WARN(logger_, "No way out, %.2f m from the nearest obstacle", from_);
      return ResultStatus{Status::FAILED, Action::Result::COLLISION_AHEAD};
    }
    return ResultStatus{Status::SUCCEEDED, Action::Result::NONE};
  }

  ResultStatus onCycleUpdate() override
  {
    if (allowance_.seconds() > 0.0 && clock_->now() > end_time_) {
      stopRobot();
      RCLCPP_WARN(logger_, "Escape ran out of time");
      return ResultStatus{Status::FAILED, Action::Result::TIMEOUT};
    }
    std::vector<View> views;
    if (!look(views)) {
      stopRobot();
      return ResultStatus{Status::FAILED, Action::Result::TF_ERROR};
    }
    const Pose2D & pose = views.front().pose;
    const double travelled = std::hypot(pose.x - start_.x, pose.y - start_.y);
    feedback_->distance_traveled = static_cast<float>(travelled);
    action_server_->publish_feedback(feedback_);

    double now;
    bool too_near;
    {
      const Locked locked(views);
      now = clearance(views, REACH);
      too_near = !body_check_->clear(views);
    }
    const double waited = (clock_->now() - started_).seconds();
    const bool held = waited > HELD && travelled < HELD_DISTANCE;
    if (now >= clearance_) {
      stopRobot();
      RCLCPP_INFO(logger_, "Escaped, %.2f m from the nearest obstacle", now);
      return ResultStatus{Status::SUCCEEDED, Action::Result::NONE};
    }
    if (too_near) {
      // The gait drifted the body nearer than planned, and every planned way
      // would now fail the same check: plan again from here.
      RCLCPP_INFO(logger_, "Escape came too near an obstacle, planning again");
      if (!plan(views, now)) {
        stopRobot();
        RCLCPP_WARN(logger_, "No way out, %.2f m from the nearest obstacle", now);
        return ResultStatus{Status::FAILED, Action::Result::COLLISION_AHEAD};
      }
    } else if (held) {
      if (next_ == motions_.size()) {
        stopRobot();
        RCLCPP_WARN(logger_, "Escape held every way, %.2f m from the nearest obstacle", now);
        return ResultStatus{Status::FAILED, Action::Result::COLLISION_AHEAD};
      }
      RCLCPP_INFO(logger_, "Escape held, trying the next way");
      take_next(pose, now);
    } else if (travelled >= distance_) {
      stopRobot();
      if (now > from_) {
        RCLCPP_INFO(logger_, "Escaped, %.2f m from the nearest obstacle", now);
        return ResultStatus{Status::SUCCEEDED, Action::Result::NONE};
      }
      RCLCPP_WARN(logger_, "Escape gained nothing, %.2f m from the nearest obstacle", now);
      return ResultStatus{Status::FAILED, Action::Result::COLLISION_AHEAD};
    }

    auto command = std::make_unique<geometry_msgs::msg::TwistStamped>();
    command->header.stamp = clock_->now();
    command->header.frame_id = robot_base_frame_;
    command->twist = motion_;
    vel_pub_->publish(std::move(command));
    return ResultStatus{Status::RUNNING, Action::Result::NONE};
  }

  nav2_core::CostmapInfoType getResourceInfo() override
  {
    return nav2_core::CostmapInfoType::BOTH;
  }

protected:
  void onConfigure() override
  {
    auto node = std::dynamic_pointer_cast<nav2_util::LifecycleNode>(node_.lock());
    if (!node) {
      throw std::runtime_error("Failed to lock lifecycle node");
    }
    const auto parameter = [&](const std::string & name, double fallback, double & value) {
        nav2_util::declare_parameter_if_not_declared(
          node, behavior_name_ + "." + name, rclcpp::ParameterValue(fallback));
        node->get_parameter(behavior_name_ + "." + name, value);
      };
    parameter("clearance", CLEARANCE, clearance_);
    parameter("turn_rate", TURN_RATE, turn_rate_);
    parameter("lateral_speed", LATERAL_SPEED, lateral_speed_);
    parameter("floor", FLOOR, floor_);
    nav2_util::declare_parameter_if_not_declared(
      node, behavior_name_ + ".footprint", rclcpp::ParameterValue(std::string(FOOTPRINT)));
    const std::string footprint = node->get_parameter(behavior_name_ + ".footprint").as_string();
    if (!nav2_costmap_2d::makeFootprintFromString(footprint, body_)) {
      RCLCPP_ERROR(
        logger_, "Escape cannot read footprint %s, using the Go2's", footprint.c_str());
      nav2_costmap_2d::makeFootprintFromString(FOOTPRINT, body_);
    }
    std::string local_topic, global_topic;
    node->get_parameter("local_costmap_topic", local_topic);
    node->get_parameter("global_costmap_topic", global_topic);
    local_costmap_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, local_topic);
    global_costmap_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, global_topic);
  }

private:
  // The ways out from where the robot stands, best first, and the first taken;
  // false when there is none.
  bool plan(const std::vector<View> & views, double from)
  {
    {
      const Locked locked(views);
      body_check_.emplace(views, body_, floor_);
      motions_ = escape_motions(
        views, *body_check_, MotionLimits{distance_, speed_, lateral_speed_, turn_rate_}, REACH);
    }
    if (motions_.empty()) {
      return false;
    }
    next_ = 0;
    take_next(views.front().pose, from);
    return true;
  }

  void take_next(const Pose2D & pose, double from)
  {
    motion_ = motions_[next_++];
    start_ = pose;
    started_ = clock_->now();
    RCLCPP_INFO(
      logger_,
      "Escaping from %.2f m of the nearest obstacle at %.2f m/s ahead, %.2f m/s left, %.2f rad/s",
      from, motion_.linear.x, motion_.linear.y, motion_.angular.z);
  }

  // The local costmap first, then the global one, each with the robot's pose
  // in its frame.
  bool look(std::vector<View> & views)
  {
    views.resize(2);
    return view(*local_costmap_, local_frame_, views[0]) &&
           view(*global_costmap_, global_frame_, views[1]);
  }

  bool view(nav2_costmap_2d::CostmapSubscriber & subscriber, const std::string & frame, View & out)
  {
    geometry_msgs::msg::PoseStamped stamped;
    if (!nav2_util::getCurrentPose(
        stamped, *tf_, frame, robot_base_frame_, transform_tolerance_))
    {
      RCLCPP_ERROR(logger_, "Escape has no robot pose in %s", frame.c_str());
      return false;
    }
    out.pose = {stamped.pose.position.x, stamped.pose.position.y,
      tf2::getYaw(stamped.pose.orientation)};
    try {
      out.costmap = subscriber.getCostmap();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_, "Escape has no costmap in %s: %s", frame.c_str(), error.what());
      return false;
    }
    return true;
  }

  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> local_costmap_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> global_costmap_;
  Action::Feedback::SharedPtr feedback_{std::make_shared<Action::Feedback>()};
  double clearance_{CLEARANCE};
  double turn_rate_{TURN_RATE};
  double lateral_speed_{LATERAL_SPEED};
  double floor_{FLOOR};
  nav2_costmap_2d::Footprint body_;
  std::optional<BodyCheck> body_check_;
  double distance_{0.0};
  double speed_{0.0};
  double from_{0.0};
  std::vector<geometry_msgs::msg::Twist> motions_;
  size_t next_{0};
  Pose2D start_{0.0, 0.0, 0.0};
  rclcpp::Time started_;
  geometry_msgs::msg::Twist motion_;
  rclcpp::Duration allowance_{0, 0};
  rclcpp::Time end_time_;
};
}  // namespace go2_nav

PLUGINLIB_EXPORT_CLASS(go2_nav::Escape, nav2_core::Behavior)

// Copyright 2026 INF3995-102
//
// The escape recovery, for a robot whose centre has ended up within
// robot_radius of an obstacle: it drives the robot out, slowly, the way
// escape_plan.hpp picks from the local and global costmaps.
//
// Nav2's BackUp, DriveOnHeading and Spin cannot, since each first checks the
// footprint where the robot stands, and that footprint touches the obstacle.
// This one skips that check, but its commands still pass through the velocity
// smoother and the collision monitor, which hold any that would drive into
// something.
//
// It serves a BackUp action, so a behavior tree calls it as
//   <BackUp server_name="escape" backup_dist="0.30" backup_speed="0.10"/>
// backup_dist being the furthest it drives and backup_speed its speed. It
// succeeds once the robot's centre is `clearance` from every lethal cell, or it
// has driven backup_dist and gained clearance. It fails at once when the robot
// is already that clear, or no direction gains any, so a RoundRobin of
// recoveries moves straight on to the next.

#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_behaviors/timed_behavior.hpp>
#include <nav2_costmap_2d/costmap_subscriber.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>

#include "go2_nav/escape_plan.hpp"

namespace go2_nav
{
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
    start_ = views.front().pose;
    from_ = clearance(views, REACH);
    if (from_ >= clearance_) {
      RCLCPP_INFO(logger_, "No escape needed, %.2f m from the nearest obstacle", from_);
      return ResultStatus{Status::FAILED, Action::Result::NONE};
    }
    const auto motion = escape_motion(views, distance_, speed_, turn_rate_, REACH);
    if (!motion) {
      RCLCPP_WARN(logger_, "No way out, %.2f m from the nearest obstacle", from_);
      return ResultStatus{Status::FAILED, Action::Result::COLLISION_AHEAD};
    }
    motion_ = *motion;
    RCLCPP_INFO(
      logger_, "Escaping from %.2f m of the nearest obstacle at %.2f m/s, %.2f rad/s", from_,
      motion_.linear, motion_.angular);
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
    const double now = clearance(views, REACH);
    const double travelled = std::hypot(pose.x - start_.x, pose.y - start_.y);
    feedback_->distance_traveled = static_cast<float>(travelled);
    action_server_->publish_feedback(feedback_);

    if (now >= clearance_ || travelled >= distance_) {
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
    command->twist.linear.x = motion_.linear;
    command->twist.angular.z = motion_.angular;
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
    nav2_util::declare_parameter_if_not_declared(
      node, behavior_name_ + ".clearance", rclcpp::ParameterValue(0.45));
    nav2_util::declare_parameter_if_not_declared(
      node, behavior_name_ + ".turn_rate", rclcpp::ParameterValue(0.2));
    node->get_parameter(behavior_name_ + ".clearance", clearance_);
    node->get_parameter(behavior_name_ + ".turn_rate", turn_rate_);
    std::string local_topic, global_topic;
    node->get_parameter("local_costmap_topic", local_topic);
    node->get_parameter("global_costmap_topic", global_topic);
    local_costmap_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, local_topic);
    global_costmap_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, global_topic);
  }

private:
  // Metres around the robot searched for obstacles.
  static constexpr double REACH = 1.0;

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

    std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
    try {
      costmap = subscriber.getCostmap();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_, "Escape has no costmap in %s: %s", frame.c_str(), error.what());
      return false;
    }
    out.grid.width = costmap->getSizeInCellsX();
    out.grid.height = costmap->getSizeInCellsY();
    out.grid.resolution = costmap->getResolution();
    out.grid.origin_x = costmap->getOriginX();
    out.grid.origin_y = costmap->getOriginY();
    const unsigned char * cells = costmap->getCharMap();
    out.grid.cost.assign(cells, cells + static_cast<size_t>(out.grid.width) * out.grid.height);
    return true;
  }

  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> local_costmap_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> global_costmap_;
  Action::Feedback::SharedPtr feedback_{std::make_shared<Action::Feedback>()};
  double clearance_{0.45};
  double turn_rate_{0.2};
  double distance_{0.0};
  double speed_{0.0};
  double from_{0.0};
  Pose2D start_{0.0, 0.0, 0.0};
  Motion motion_{0.0, 0.0};
  rclcpp::Duration allowance_{0, 0};
  rclcpp::Time end_time_;
};
}  // namespace go2_nav

PLUGINLIB_EXPORT_CLASS(go2_nav::Escape, nav2_core::Behavior)

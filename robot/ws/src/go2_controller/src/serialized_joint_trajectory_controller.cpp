// Copyright 2026 INF3995-102
#include <mutex>
#include <optional>

#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace go2_controller
{

// JointTrajectoryController, with every instance in the process updated one at a time, on
// Gazebo's time.
class SerializedJointTrajectoryController
  : public joint_trajectory_controller::JointTrajectoryController
{
public:
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override
  {
    sim_time_.reset();
    return JointTrajectoryController::on_activate(previous_state);
  }

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/) override
  {
    static std::mutex update_mutex;
    const std::lock_guard<std::mutex> lock(update_mutex);
    const auto period = rclcpp::Duration::from_seconds(1.0 / get_update_rate());
    sim_time_ = sim_time_ ? *sim_time_ + period : time;
    return JointTrajectoryController::update(*sim_time_, period);
  }

private:
  std::optional<rclcpp::Time> sim_time_;
};

}  // namespace go2_controller

PLUGINLIB_EXPORT_CLASS(
  go2_controller::SerializedJointTrajectoryController,
  controller_interface::ControllerInterface)

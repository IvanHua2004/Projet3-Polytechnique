#include <mutex>
#include <optional>

#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace go2_controller
{

// JointTrajectoryController, with every instance in the process updated one at a time, on
// Gazebo's time.
//
// The stock controller reorders each new trajectory through a function-local static buffer
// (sort_to_local_joint_order), shared by every instance in the process. Gazebo runs all the
// robots' controller managers in one process and updates them in parallel, so with two robots
// one's joint targets come out holding the other's: identify one robot and both wiggle.
//
// Gazebo calls update() once per control period of its simulated time, but the controller
// manager passes the time of its ROS clock, which follows the /clock bridge. When that bridge
// stalls (a loaded machine, a ros2 command joining the graph), the time stops: the legs keep
// their last torques while the robot keeps moving. When /clock catches up, the time leaps and
// the PID kicks. Every robot then falls at once, often onto its back. So the time here counts
// control periods instead.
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

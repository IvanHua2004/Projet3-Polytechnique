#include <mutex>

#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace go2_controller
{

// JointTrajectoryController, with every instance in the process updated one at a time.
//
// The stock controller reorders each new trajectory through a function-local static buffer
// (sort_to_local_joint_order), shared by every instance in the process. Gazebo runs all the
// robots' controller managers in one process and updates them in parallel, so with two robots
// one's joint targets come out holding the other's: identify one robot and both wiggle.
class SerializedJointTrajectoryController
  : public joint_trajectory_controller::JointTrajectoryController
{
public:
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    static std::mutex update_mutex;
    const std::lock_guard<std::mutex> lock(update_mutex);
    return JointTrajectoryController::update(time, period);
  }
};

}  // namespace go2_controller

PLUGINLIB_EXPORT_CLASS(
  go2_controller::SerializedJointTrajectoryController,
  controller_interface::ControllerInterface)

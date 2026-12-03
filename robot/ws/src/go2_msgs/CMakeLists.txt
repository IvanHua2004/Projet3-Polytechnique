cmake_minimum_required(VERSION 3.8)
project(go2_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ExplorationGoal.msg"
  "msg/RobotState.msg"
  "msg/SafetyAlert.msg"
  "msg/ExplorationStatus.msg"
  "msg/TrajectoryStatus.msg"
  "msg/PatrolSnapshot.msg"
  "msg/SemanticObject.msg"
  "msg/SemanticObjectArray.msg"
  "srv/SelfIdentify.srv"
  "srv/StartMission.srv"
  "srv/StopMission.srv"
  "srv/ReturnHome.srv"
  "srv/SetBatteryThreshold.srv"
  "srv/StartExploration.srv"
  "srv/StopExploration.srv"
  "srv/SpawnObstacle.srv"
  "srv/RemoveObstacle.srv"
  "srv/FollowTrajectory.srv"
  "srv/SetGeofence.srv"
  "srv/StartPatrol.srv"
  "srv/ResetSimulation.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  # Q000 only; see the note in the config file.
  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  # D213 and D212 are mutually exclusive rules about where a multi-line
  # docstring summary starts. ament already ignores D212, so ignoring D213 too
  # would leave neither enforced; we keep the summary on the first line, which
  # is what D212 describes.
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()
endif()

ament_package()
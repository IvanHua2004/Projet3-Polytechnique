cmake_minimum_required(VERSION 3.8)
project(go2_state_manager LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(go2_nav REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(STATE_MANAGER_DEPENDENCIES
  action_msgs
  controller_manager_msgs
  geometry_msgs
  go2_msgs
  lifecycle_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  rclcpp_components
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

# Only its services: ament_target_dependencies would link its RViz plugin too.
set(SLAM_TOOLBOX_SERVICES slam_toolbox::slam_toolbox__rosidl_typesupport_cpp)

set(STATE_MANAGER_SOURCES
  src/fallback_service.cpp
  src/geofence_guard.cpp
  src/identify_gesture_player.cpp
  src/mapping_pauser.cpp
  src/mission_runner.cpp
  src/patrol.cpp
  src/readiness_monitor.cpp
  src/return_home.cpp
  src/robot_base.cpp
  src/state_machine.cpp
  src/state_manager.cpp
  src/state_manager_rules.cpp
  src/state_manager_services.cpp
  src/trajectory_follower.cpp
)

add_library(state_manager_math STATIC
  src/battery_model.cpp
  src/battery_monitor.cpp
  src/fall_detector.cpp
  src/geofence_policy.cpp
  src/home_pose_tracker.cpp
  src/identify_gesture.cpp
  src/pose_math.cpp
  src/slope_detector.cpp
  src/status_line.cpp
)
set_target_properties(state_manager_math PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(state_manager_math PUBLIC include)
target_link_libraries(state_manager_math go2_nav::go2_nav_geofence)
ament_target_dependencies(state_manager_math geometry_msgs go2_msgs)

add_library(state_manager_component SHARED ${STATE_MANAGER_SOURCES})
target_include_directories(state_manager_component PUBLIC include)
target_link_libraries(state_manager_component state_manager_math go2_nav::go2_nav_geofence
  go2_nav::go2_nav_robot_frames ${SLAM_TOOLBOX_SERVICES})
ament_target_dependencies(state_manager_component ${STATE_MANAGER_DEPENDENCIES})
rclcpp_components_register_node(state_manager_component
  PLUGIN "go2_state_manager::StateManager"
  EXECUTABLE state_manager_node
)

install(TARGETS state_manager_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_cpplint()
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_uncrustify()
  ament_xmllint()

  add_library(state_manager_testable STATIC ${STATE_MANAGER_SOURCES})
  target_include_directories(state_manager_testable PUBLIC include)
  target_compile_definitions(state_manager_testable PUBLIC STATE_MANAGER_INTERNALS=public)
  target_link_libraries(state_manager_testable state_manager_math go2_nav::go2_nav_geofence
    go2_nav::go2_nav_robot_frames ${SLAM_TOOLBOX_SERVICES})
  ament_target_dependencies(state_manager_testable ${STATE_MANAGER_DEPENDENCIES})

  # The ROS tests get a domain of their own: they publish /clock and robot topics, which
  # would otherwise reach a simulation running on the same machine, and vice versa.
  ament_add_ros_isolated_gtest(test_state_manager
    test/test_battery.cpp
    test/test_fall.cpp
    test/test_fallback.cpp
    test/test_geofence.cpp
    test/test_identify.cpp
    test/test_mission.cpp
    test/test_nav2_restart.cpp
    test/test_odometry.cpp
    test/test_patrol.cpp
    test/test_return_home.cpp
    test/test_slam_activation.cpp
    test/test_slope.cpp
    test/test_state_machine.cpp
    test/test_trajectory.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_state_manager state_manager_testable)
  ament_target_dependencies(test_state_manager rosgraph_msgs)

  ament_add_ros_isolated_gtest(test_patrol_mapping test/test_patrol_mapping.cpp TIMEOUT 120)
  target_link_libraries(test_patrol_mapping state_manager_testable)

  ament_add_gtest(test_state_manager_math
    test/test_battery_model.cpp
    test/test_battery_monitor.cpp
    test/test_fall_detector.cpp
    test/test_geofence_policy.cpp
    test/test_home_pose_tracker.cpp
    test/test_identify_gesture.cpp
    test/test_pose_math.cpp
    test/test_progress.cpp
    test/test_slope_detector.cpp
    test/test_status_line.cpp
  )
  target_link_libraries(test_state_manager_math state_manager_math)
endif()

ament_package()

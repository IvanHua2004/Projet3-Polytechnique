cmake_minimum_required(VERSION 3.8)
project(go2_controller)

add_compile_options(-std=c++17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
set(CMAKE_WARN_DEPRECATED OFF)
find_package(joint_trajectory_controller REQUIRED)
unset(CMAKE_WARN_DEPRECATED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)

set(dependencies
  rclcpp
  geometry_msgs
  go2_msgs
  tf2_ros
)

add_executable(node_controller
  src/main.cpp
  src/node_controller.cpp
)
target_include_directories(node_controller PRIVATE include)
ament_target_dependencies(node_controller ${dependencies})

install(TARGETS node_controller
  DESTINATION lib/${PROJECT_NAME}
)

# Loaded by each robot's controller_manager, inside Gazebo; see ros_control.yaml.
add_library(serialized_joint_trajectory_controller SHARED
  src/serialized_joint_trajectory_controller.cpp
)
ament_target_dependencies(serialized_joint_trajectory_controller
  controller_interface
  joint_trajectory_controller
  pluginlib
)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS serialized_joint_trajectory_controller
  LIBRARY DESTINATION lib
)

if(BUILD_TESTING)
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_cpplint()
  ament_lint_cmake()
  ament_uncrustify()
  ament_xmllint()

  add_library(node_controller_testable STATIC src/node_controller.cpp)
  target_include_directories(node_controller_testable PUBLIC include)
  target_compile_definitions(node_controller_testable PUBLIC NODE_CONTROLLER_INTERNALS=public)
  ament_target_dependencies(node_controller_testable ${dependencies})

  ament_add_gtest(node_controller_test
    test/node_controller_test.cpp
  )
  target_link_libraries(node_controller_test node_controller_testable)
endif()

ament_package()

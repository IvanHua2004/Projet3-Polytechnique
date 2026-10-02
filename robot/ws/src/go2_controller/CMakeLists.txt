cmake_minimum_required(VERSION 3.8)
project(go2_controller)

add_compile_options(-std=c++17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

set(dependencies
  rclcpp
  controller_manager_msgs
  geometry_msgs
  go2_msgs
  nav2_msgs
  rclcpp_action
)

add_executable(node_controller
  src/main.cpp
  src/node_controller.cpp
  src/algorithm_process.cpp
  src/identify_gesture.cpp
)
target_include_directories(node_controller PRIVATE include)
ament_target_dependencies(node_controller ${dependencies})

install(TARGETS node_controller
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  find_package(ament_cmake_gtest REQUIRED)

  ament_lint_cmake()
  ament_xmllint()

  ament_add_gtest(test_identify_gesture
    test/test_identify_gesture.cpp
    src/identify_gesture.cpp
  )
  target_include_directories(test_identify_gesture PRIVATE include)
  ament_target_dependencies(test_identify_gesture geometry_msgs)
endif()

ament_package()

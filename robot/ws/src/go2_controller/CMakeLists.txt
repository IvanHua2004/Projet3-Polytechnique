cmake_minimum_required(VERSION 3.8)
project(go2_controller)

add_compile_options(-std=c++17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(go2_msgs REQUIRED)

set(dependencies
  rclcpp
  go2_msgs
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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_lint_cmake()
  ament_xmllint()

  ament_add_gtest(node_controller_test
    test/node_controller_test.cpp
  )
  target_include_directories(node_controller_test PRIVATE include)
  ament_target_dependencies(node_controller_test
    rclcpp
    go2_msgs
  )
endif()

ament_package()

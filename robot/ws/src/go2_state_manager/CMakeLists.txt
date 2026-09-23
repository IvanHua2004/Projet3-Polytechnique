cmake_minimum_required(VERSION 3.8)
project(go2_state_manager)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(state_manager_node src/state_manager_node.cpp)
ament_target_dependencies(state_manager_node
  action_msgs
  geometry_msgs
  go2_msgs
  nav_msgs
  rclcpp
)

install(TARGETS state_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()

  ament_add_gtest(state_manager_node_test
    test/state_manager_node_test.cpp
  )
  target_compile_features(state_manager_node_test PRIVATE cxx_std_17)
  ament_target_dependencies(state_manager_node_test
    action_msgs
    geometry_msgs
    go2_msgs
    nav_msgs
    rclcpp
  )
endif()

ament_package()

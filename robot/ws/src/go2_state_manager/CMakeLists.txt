cmake_minimum_required(VERSION 3.8)
project(go2_state_manager LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(state_manager_node
  src/state_manager_node.cpp
  src/identify_gesture.cpp
  src/fallback_service.cpp
)
target_include_directories(state_manager_node PRIVATE include)
ament_target_dependencies(state_manager_node
  action_msgs
  geometry_msgs
  go2_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
)

install(TARGETS state_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()

  ament_add_gtest(state_manager_node_test
    test/state_manager_node_test.cpp
    src/identify_gesture.cpp
    src/fallback_service.cpp
    TIMEOUT 120
  )
  target_compile_features(state_manager_node_test PRIVATE cxx_std_17)
  target_include_directories(state_manager_node_test PRIVATE include)
  ament_target_dependencies(state_manager_node_test
    action_msgs
    geometry_msgs
    go2_msgs
    nav2_msgs
    nav_msgs
    rclcpp
    rclcpp_action
    std_srvs
  )

  ament_add_gtest(test_identify_gesture
    test/test_identify_gesture.cpp
    src/identify_gesture.cpp
  )
  target_compile_features(test_identify_gesture PRIVATE cxx_std_17)
  target_include_directories(test_identify_gesture PRIVATE include)
  ament_target_dependencies(test_identify_gesture
    geometry_msgs
  )
endif()

ament_package()

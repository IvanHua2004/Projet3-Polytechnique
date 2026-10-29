cmake_minimum_required(VERSION 3.8)
project(go2_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# The scan split around the other robots. Free of ROS, so it is unit tested.
add_library(go2_nav_scan_filter STATIC src/scan_filter.cpp)
target_include_directories(go2_nav_scan_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# Runs during every multi-robot mission, started by launch/slam.launch.py.
add_executable(robot_scan_filter src/robot_scan_filter.cpp)
target_link_libraries(robot_scan_filter
  go2_nav_scan_filter
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

install(TARGETS robot_scan_filter
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_add_gtest(test_scan_filter test/test_scan_filter.cpp)
  target_link_libraries(test_scan_filter go2_nav_scan_filter)

  ament_add_pytest_test(test_slam_parameter_rewrite test/test_slam_parameter_rewrite.py)

  ament_cpplint()
  # Q000 only; see the note in the config file.
  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  # D213 and D212 are mutually exclusive rules about where a multi-line
  # docstring summary starts. ament already ignores D212, so ignoring D213 too
  # would leave neither enforced; we keep the summary on the first line, which
  # is what D212 describes.
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_uncrustify()
  ament_xmllint()
endif()

ament_package()

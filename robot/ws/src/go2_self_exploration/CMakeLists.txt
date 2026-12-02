cmake_minimum_required(VERSION 3.8)
project(go2_self_exploration)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(go2_nav REQUIRED)

# Frontier Explorer library
add_library(frontier_explorer
        src/frontier_explorer.cpp
        src/robot_utils.cpp
)

target_include_directories(frontier_explorer PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(frontier_explorer
        nav_msgs
)
target_link_libraries(frontier_explorer
        go2_nav::go2_nav_geofence
)


# Frontier Explorer ROS 2 node
add_executable(frontier_explorer_node
        src/frontier_explorer_node_main.cpp
)

target_link_libraries(frontier_explorer_node
        frontier_explorer_node_lib
)

add_library(frontier_explorer_node_lib
        src/frontier_explorer_node.cpp
)

target_link_libraries(frontier_explorer_node_lib
        frontier_explorer
        go2_nav::go2_nav_robot_frames
)

ament_target_dependencies(frontier_explorer_node_lib
        rclcpp
        rclcpp_action
        nav_msgs
        geometry_msgs
        tf2
        tf2_ros
        nav2_msgs
        go2_msgs
)

# Install
install(
        DIRECTORY include/
        DESTINATION include
)

install(
        DIRECTORY launch
        DESTINATION share/${PROJECT_NAME}
)

install(
        TARGETS frontier_explorer
        frontier_explorer_node_lib
        frontier_explorer_node
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Tests and linting
if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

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

  ament_add_gtest(test_frontier_explorer
          test/test_frontier_explorer.cpp
  )

  target_link_libraries(test_frontier_explorer
          frontier_explorer
  )

  ament_target_dependencies(test_frontier_explorer
          nav_msgs
  )

  ament_add_gtest(test_frontier_explorer_node
          test/test_frontier_explorer_node.cpp
  )
  target_link_libraries(test_frontier_explorer_node
          frontier_explorer_node_lib
  )
  ament_target_dependencies(test_frontier_explorer_node
          rclcpp
          rclcpp_action
          nav_msgs
          geometry_msgs
          tf2
          tf2_ros
          nav2_msgs
          go2_msgs
  )

endif()

ament_package()

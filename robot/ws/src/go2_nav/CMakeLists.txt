cmake_minimum_required(VERSION 3.8)
project(go2_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

# World files, the scoring of a dodge, the scan split around other robots, map
# comparison, and the tools' flags. Free of ROS, so all of it is unit tested.
add_library(go2_nav_geometry STATIC
  src/avoidance.cpp
  src/command_line.cpp
  src/map_compare.cpp
  src/scan_filter.cpp
  src/trial_files.cpp
  src/world_geometry.cpp
)
target_include_directories(go2_nav_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(go2_nav_geometry PUBLIC tinyxml2::tinyxml2)

# The Nav2 action client the tools share.
add_library(go2_nav_navigator STATIC src/navigator.cpp)
target_link_libraries(go2_nav_navigator PUBLIC
  go2_nav_geometry
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${nav2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

add_executable(go_to src/go_to.cpp)
target_link_libraries(go_to go2_nav_navigator)

add_executable(map_world src/map_world.cpp)
target_link_libraries(map_world go2_nav_navigator)

# Obstacles created and removed through Gazebo, for the two trial tools.
add_library(go2_nav_spawner STATIC src/spawner.cpp)
target_link_libraries(go2_nav_spawner PUBLIC
  go2_nav_geometry
  gz-msgs::gz-msgs
  gz-transport::gz-transport
)

add_executable(obstacle_trial src/obstacle_trial.cpp)
target_link_libraries(obstacle_trial
  go2_nav_navigator
  go2_nav_spawner
  ${geometry_msgs_TARGETS}
)

add_executable(obstacle_drop src/obstacle_drop.cpp)
target_link_libraries(obstacle_drop go2_nav_navigator go2_nav_spawner)

# Exploration maps against map_world's reference; map_io loads maps as Nav2 does.
add_executable(compare_maps src/compare_maps.cpp)
target_include_directories(compare_maps PRIVATE ${nav2_map_server_INCLUDE_DIRS})
target_link_libraries(compare_maps
  go2_nav_geometry
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${nav2_map_server_LIBRARIES}
)

# Runs during every multi-robot mission, started by launch/slam.launch.py.
add_executable(robot_scan_filter src/robot_scan_filter.cpp)
target_link_libraries(robot_scan_filter
  go2_nav_geometry
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

add_library(go2_nav_map_merge STATIC src/map_merge.cpp)
target_include_directories(go2_nav_map_merge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

add_executable(map_merger src/map_merger.cpp)
target_link_libraries(map_merger
  go2_nav_map_merge
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
)

install(TARGETS compare_maps go_to map_merger map_world obstacle_drop obstacle_trial
  robot_scan_filter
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

  ament_add_gtest(test_map_merge test/test_map_merge.cpp)
  target_link_libraries(test_map_merge go2_nav_map_merge)

  # The hand-written arena, and the generator behind randomize:=true, read and
  # run straight from the source tree.
  set(ARENA_SDF "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/worlds/arena.sdf")
  set(GENERATE_WORLD "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/scripts/generate_world.py")
  foreach(test test_avoidance test_command_line test_map_compare test_scan_filter
      test_trial_files test_world_geometry)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} go2_nav_geometry)
    target_compile_definitions(${test} PRIVATE
      ARENA_SDF="${ARENA_SDF}"
      GENERATE_WORLD="${GENERATE_WORLD}"
    )
  endforeach()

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

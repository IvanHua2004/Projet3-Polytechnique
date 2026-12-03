cmake_minimum_required(VERSION 3.8)
project(go2_sim_tools)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sdformat_vendor REQUIRED)
find_package(sdformat REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# World files, the scoring of a dodge, map comparison, obstacle placement, the
# tools' flags and the clock relay's throttle. Free of ROS, so all of it is
# unit tested.
add_library(go2_sim_tools_geometry STATIC
  src/avoidance.cpp
  src/clock_throttle.cpp
  src/command_line.cpp
  src/map_compare.cpp
  src/obstacle_request.cpp
  src/trial_files.cpp
  src/world_geometry.cpp
)
target_include_directories(go2_sim_tools_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(go2_sim_tools_geometry PRIVATE sdformat::sdformat)

# The Nav2 action client the tools share.
add_library(go2_sim_tools_navigator STATIC src/navigator.cpp)
target_link_libraries(go2_sim_tools_navigator PUBLIC
  go2_sim_tools_geometry
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${nav2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

add_executable(go_to src/go_to.cpp)
target_link_libraries(go_to go2_sim_tools_navigator)

add_executable(map_world src/map_world.cpp)
target_link_libraries(map_world go2_sim_tools_navigator)

# Obstacles created and removed through Gazebo's own transport.
add_library(go2_sim_tools_spawner STATIC src/spawner.cpp)
target_link_libraries(go2_sim_tools_spawner PUBLIC
  go2_sim_tools_geometry
  gz-msgs::gz-msgs
  gz-transport::gz-transport
)

add_executable(obstacle_trial src/obstacle_trial.cpp)
target_link_libraries(obstacle_trial
  go2_sim_tools_navigator
  go2_sim_tools_spawner
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
)

add_executable(obstacle_drop src/obstacle_drop.cpp)
target_link_libraries(obstacle_drop
  go2_sim_tools_navigator
  go2_sim_tools_spawner
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

# /spawn_obstacle and /remove_obstacle, started by go2_bringup's world.launch.py.
add_executable(obstacle_bridge src/obstacle_bridge.cpp)
target_link_libraries(obstacle_bridge
  go2_sim_tools_spawner
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${go2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

# Gazebo's clock on ROS's /clock, thinned out; started by world.launch.py.
add_executable(clock_relay src/clock_relay.cpp)
target_link_libraries(clock_relay
  go2_sim_tools_geometry
  gz-msgs::gz-msgs
  gz-transport::gz-transport
  rclcpp::rclcpp
  ${rosgraph_msgs_TARGETS}
)

# Exploration maps against map_world's reference; map_io loads maps as Nav2 does.
add_executable(compare_maps src/compare_maps.cpp)
target_include_directories(compare_maps PRIVATE ${nav2_map_server_INCLUDE_DIRS})
target_link_libraries(compare_maps
  go2_sim_tools_geometry
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${nav2_map_server_LIBRARIES}
)

install(TARGETS clock_relay compare_maps go_to map_world obstacle_bridge obstacle_drop
  obstacle_trial
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_cpplint REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  # The hand-written arena, and the generator behind randomize:=true, read and
  # run straight from the source tree.
  set(ARENA_SDF "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/worlds/arena.sdf")
  set(TUNNELS_SDF "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/worlds/tunnels.sdf")
  set(GENERATE_WORLD "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/scripts/generate_world.py")
  set(PANEL_MODELS "${CMAKE_CURRENT_SOURCE_DIR}/../go2_sim_world/models")
  foreach(test test_avoidance test_clock_throttle test_command_line test_map_compare
      test_obstacle_request test_trial_files test_world_geometry)
    ament_add_gtest(${test} test/${test}.cpp ENV GZ_SIM_RESOURCE_PATH=${PANEL_MODELS})
    target_link_libraries(${test} go2_sim_tools_geometry)
    target_compile_definitions(${test} PRIVATE
      ARENA_SDF="${ARENA_SDF}"
      TUNNELS_SDF="${TUNNELS_SDF}"
      GENERATE_WORLD="${GENERATE_WORLD}"
      PANEL_MODELS="${PANEL_MODELS}"
    )
  endforeach()
  # It reads the panel's model files itself.
  target_link_libraries(test_obstacle_request sdformat::sdformat)

  ament_cpplint()
  ament_lint_cmake()
  ament_uncrustify()
  ament_xmllint()
endif()

ament_package()

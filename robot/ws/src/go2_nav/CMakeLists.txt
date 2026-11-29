cmake_minimum_required(VERSION 3.8)
project(go2_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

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

# The ground told from what stands on it in the Velodyne's cloud. Free of ROS,
# so it is unit tested.
add_library(go2_nav_ground_filter STATIC src/ground_filter.cpp)
target_include_directories(go2_nav_ground_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# Ahead of pointcloud_to_laserscan on every robot, started by
# launch/scan_converter.launch.py.
add_executable(ground_filter src/ground_filter_node.cpp)
target_link_libraries(ground_filter
  go2_nav_ground_filter
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

# Drops found in the depth camera's cloud, and which commands head for one.
# Free of ROS, so it is unit tested.
add_library(go2_nav_cliff STATIC src/cliff_detector.cpp src/cliff_guard.cpp)
target_include_directories(go2_nav_cliff PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# Between every velocity command and the gait, started by go2_bringup's
# robot.launch.py on every robot that has its depth camera.
add_executable(cliff_guard src/cliff_guard_node.cpp)
target_link_libraries(cliff_guard
  go2_nav_cliff
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${go2_msgs_TARGETS}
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

# Where the escape recovery drives. It reads Nav2 costmaps but needs no
# running node, so it is unit tested.
add_library(go2_nav_escape_plan STATIC src/escape_plan.cpp)
target_include_directories(go2_nav_escape_plan PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(go2_nav_escape_plan PUBLIC
  nav2_costmap_2d::nav2_costmap_2d_core
  ${geometry_msgs_TARGETS}
)
set_target_properties(go2_nav_escape_plan PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The escape recovery, loaded by behavior_server; behavior_trees/ calls it.
add_library(go2_nav_escape SHARED src/escape.cpp)
# nav2_behaviors' TimedBehavior and nav2_core are headers, exported as such.
target_include_directories(go2_nav_escape PRIVATE
  ${nav2_behaviors_INCLUDE_DIRS}
  ${nav2_core_INCLUDE_DIRS}
)
target_link_libraries(go2_nav_escape
  go2_nav_escape_plan
  nav2_costmap_2d::nav2_costmap_2d_client
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_util::nav2_util_core
  pluginlib::pluginlib
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
)
pluginlib_export_plugin_description_file(nav2_core behavior_plugins.xml)

# cliff_guard's edges in both costmaps, loaded by Nav2's costmaps.
add_library(go2_nav_cliff_layer SHARED src/cliff_layer.cpp)
target_include_directories(go2_nav_cliff_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(go2_nav_cliff_layer
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_util::nav2_util_core
  pluginlib::pluginlib
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

# The operator's safety zone as plane geometry (R.F.19), and how far toward a goal off a
# robot's own map Nav2 can go. Free of ROS, so it is
# unit tested; exported, as the state manager and the explorer use it too.
add_library(go2_nav_geofence STATIC src/geofence.cpp src/map_reach.cpp)
target_include_directories(go2_nav_geofence PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
set_target_properties(go2_nav_geofence PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The robots in TF and the step toward a goal on a robot's own map, shared by the state manager
# and the explorer.
add_library(go2_nav_robot_frames STATIC src/robot_frames.cpp)
target_include_directories(go2_nav_robot_frames PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(go2_nav_robot_frames PUBLIC
  go2_nav_geofence
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)
set_target_properties(go2_nav_robot_frames PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Outside the safety zone made lethal in both costmaps, loaded by Nav2's costmaps.
add_library(go2_nav_geofence_layer SHARED src/geofence_layer.cpp)
target_include_directories(go2_nav_geofence_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(go2_nav_geofence_layer
  go2_nav_geofence
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_util::nav2_util_core
  pluginlib::pluginlib
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(TARGETS cliff_guard ground_filter map_merger robot_scan_filter
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS go2_nav_escape go2_nav_cliff_layer go2_nav_geofence_layer
  LIBRARY DESTINATION lib
)
install(TARGETS go2_nav_geofence go2_nav_robot_frames
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
)
install(FILES include/go2_nav/geofence.hpp include/go2_nav/map_reach.hpp
  include/go2_nav/robot_frames.hpp
  DESTINATION include/${PROJECT_NAME}/go2_nav
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs nav_msgs rclcpp tf2 tf2_ros)

install(DIRECTORY behavior_trees config launch maps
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

  ament_add_gtest(test_cliff_detector test/test_cliff_detector.cpp)
  target_link_libraries(test_cliff_detector go2_nav_cliff)

  ament_add_gtest(test_cliff_guard test/test_cliff_guard.cpp)
  target_link_libraries(test_cliff_guard go2_nav_cliff)

  ament_add_gtest(test_cliff_layer test/test_cliff_layer.cpp)
  target_link_libraries(test_cliff_layer go2_nav_cliff_layer)

  ament_add_gtest(test_geofence test/test_geofence.cpp)
  target_link_libraries(test_geofence go2_nav_geofence)

  ament_add_gtest(test_map_reach test/test_map_reach.cpp)
  target_link_libraries(test_map_reach go2_nav_geofence)

  ament_add_gtest(test_robot_frames test/test_robot_frames.cpp)
  target_link_libraries(test_robot_frames go2_nav_robot_frames)

  ament_add_gtest(test_geofence_layer test/test_geofence_layer.cpp)
  target_link_libraries(test_geofence_layer go2_nav_geofence_layer)

  ament_add_gtest(test_ground_filter test/test_ground_filter.cpp)
  target_link_libraries(test_ground_filter go2_nav_ground_filter)

  ament_add_gtest(test_scan_filter test/test_scan_filter.cpp)
  target_link_libraries(test_scan_filter go2_nav_scan_filter)

  ament_add_gtest(test_escape_plan test/test_escape_plan.cpp)
  target_link_libraries(test_escape_plan go2_nav_escape_plan)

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

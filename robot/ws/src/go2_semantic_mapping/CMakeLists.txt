cmake_minimum_required(VERSION 3.8)
project(go2_semantic_mapping LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(cv_bridge REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(semantic_mapping_core STATIC
  src/categories.cpp
  src/color_segmenter.cpp
  src/localization.cpp
  src/object_tracker.cpp
  src/shape_analysis.cpp
)
set_target_properties(semantic_mapping_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(semantic_mapping_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(semantic_mapping_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(semantic_mapping_core PUBLIC ${OpenCV_LIBS})

add_library(semantic_detector_component SHARED src/semantic_detector.cpp)
target_link_libraries(semantic_detector_component semantic_mapping_core)
ament_target_dependencies(semantic_detector_component
  cv_bridge
  go2_msgs
  message_filters
  rclcpp
  rclcpp_components
  sensor_msgs
  tf2
  tf2_ros
)
rclcpp_components_register_node(semantic_detector_component
  PLUGIN "go2_semantic_mapping::SemanticDetector"
  EXECUTABLE semantic_detector_node
)

install(TARGETS semantic_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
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

  ament_add_gtest(test_semantic_mapping
    test/test_color_segmenter.cpp
    test/test_localization.cpp
    test/test_object_tracker.cpp
    test/test_gazebo_images.cpp
    test/test_shape_analysis.cpp
  )
  find_package(OpenCV REQUIRED COMPONENTS imgcodecs)
  target_link_libraries(test_semantic_mapping semantic_mapping_core ${OpenCV_LIBS})
  target_compile_definitions(test_semantic_mapping PRIVATE
    TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_package()

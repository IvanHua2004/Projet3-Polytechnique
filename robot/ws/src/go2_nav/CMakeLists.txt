cmake_minimum_required(VERSION 3.8)
project(go2_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/go_to.py scripts/map_merger.py scripts/map_world.py
  scripts/robot_scan_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

# Imported by the two scripts above rather than run. Python puts a script's own
# directory first on sys.path, so these resolve once they land beside them.
install(FILES scripts/navigator.py scripts/world_geometry.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_add_pytest_test(test_map_merger test/test_map_merger.py)
  ament_add_pytest_test(test_robot_scan_filter test/test_robot_scan_filter.py)
  ament_add_pytest_test(test_world_geometry test/test_world_geometry.py)

  # Q000 only; see the note in the config file.
  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  # D213 and D212 are mutually exclusive rules about where a multi-line
  # docstring summary starts. ament already ignores D212, so ignoring D213 too
  # would leave neither enforced; we keep the summary on the first line, which
  # is what D212 describes.
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()
endif()

ament_package()

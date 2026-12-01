cmake_minimum_required(VERSION 3.8)
project(go2_sim_world)

find_package(ament_cmake REQUIRED)

# models: the obstacles of the Gazebo window's Resource Spawner panel, which
# gui/gui.config adds and world.launch.py points Gazebo at, the objects of
# interest and look-alikes the semantic map is tested on, and the terrain
# meshes tunnels.sdf finds there as model://terrain_meshes.
install(DIRECTORY gui models worlds
  DESTINATION share/${PROJECT_NAME}
)

# Sourcing the workspace puts the models on Gazebo's resource path, so a tool
# run outside world.launch.py (map_world, go_to) still finds the model:// URIs
# of a generated world.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

# lib/<package> is where ros2 run looks, so the generator is reachable as
#   ros2 run go2_sim_world generate_world.py
install(PROGRAMS scripts/generate_world.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The linters are invoked explicitly rather than through ament_lint_auto,
  # because two of them need an argument and ament_lint_auto cannot pass one.
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  # Q000 only; see the note in the config file.
  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  # D213 and D212 are mutually exclusive rules about where a multi-line docstring summary starts.
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()

  # The generator is the first thing in this workspace with logic worth
  # testing: it either guarantees R.C.3's constraints or it does not.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_generate_world test/test_generate_world.py TIMEOUT 300)
endif()

ament_package()

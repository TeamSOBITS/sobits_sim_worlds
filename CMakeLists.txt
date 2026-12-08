cmake_minimum_required(VERSION 3.28)
project(sobits_sim_worlds)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# sobits_sim_worlds.sim_launch: launch helpers the robot bringups share
ament_python_install_package(${PROJECT_NAME})

# source install/setup.bash puts models/ on GZ_SIM_RESOURCE_PATH, so plain `gz sim` finds them
ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in"
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.sh.in")

install(DIRECTORY
  config
  launch
  models
  scripts
  worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/random_world_manager.py
  scripts/door_demo.py
  scripts/isaac_sim_control.py
  scripts/mujoco_scene.py
  scripts/mujoco_sim_server.py
  scripts/scene_demo.py
  scripts/sim_state.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  # every test/test_*.py; a test needing an optional dependency skips itself (pytest.importorskip)
  file(GLOB _python_tests RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS test/test_*.py)
  foreach(_test ${_python_tests})
    get_filename_component(_name ${_test} NAME_WE)
    ament_add_pytest_test(${_name} ${_test} TIMEOUT 300)
  endforeach()
endif()

ament_package()

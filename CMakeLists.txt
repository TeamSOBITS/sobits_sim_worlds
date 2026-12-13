cmake_minimum_required(VERSION 3.28)
project(sobits_sim_worlds)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(image_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

# sim_depth_to_mm: simulator depth (32FC1 m) to the real drivers' 16UC1 mm, clipped to the camera's range
add_library(sim_depth_to_mm SHARED src/sim_depth_to_mm.cpp)
target_compile_features(sim_depth_to_mm PUBLIC cxx_std_17)
target_include_directories(sim_depth_to_mm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(sim_depth_to_mm PUBLIC
  image_transport::image_transport
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS})
rclcpp_components_register_node(sim_depth_to_mm
  PLUGIN "sobits_sim_worlds::SimDepthToMm"
  EXECUTABLE sim_depth_to_mm_node)
install(TARGETS sim_depth_to_mm
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

# Gazebo system: pose drive of a model's free links (the floating rig), as mujoco_sim_server's and the Isaac runner's
add_library(sobits_pose_drive SHARED src/pose_drive_system.cpp)
target_compile_features(sobits_pose_drive PUBLIC cxx_std_17)
target_link_libraries(sobits_pose_drive
  gz-sim::gz-sim
  gz-plugin::register
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${tf2_msgs_TARGETS})
install(TARGETS sobits_pose_drive LIBRARY DESTINATION lib)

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
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/door_demo.py
  scripts/isaac_sim_control.py
  scripts/scene_demo.py
  scripts/sim_entity.py
  scripts/sim_state.py
  scripts/world_task.py
  scripts/world_reset_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_to_mm test/test_depth_to_mm.cpp)
  target_include_directories(test_depth_to_mm PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

  find_package(ament_cmake_pytest REQUIRED)
  # every test/test_*.py; a test needing an optional dependency skips itself (pytest.importorskip)
  file(GLOB _python_tests RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS test/test_*.py)
  foreach(_test ${_python_tests})
    get_filename_component(_name ${_test} NAME_WE)
    ament_add_pytest_test(${_name} ${_test} TIMEOUT 300)
  endforeach()
endif()

ament_package()

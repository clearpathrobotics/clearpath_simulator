cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_control_plugin LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_manager REQUIRED)
find_package(mujoco_plugin_common REQUIRED)
find_package(std_msgs REQUIRED)

# Plugin shared library. Loaded via dlopen by MuJoCo, never linked directly.
add_library(${PROJECT_NAME} SHARED
  src/mujoco_ros2_control_plugin.cpp
  src/mujoco_system.cpp
  src/mujoco_resource_manager.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE include)
target_link_libraries(${PROJECT_NAME} PRIVATE
  mujoco::mujoco
  rclcpp::rclcpp
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  controller_manager::controller_manager
  mujoco_plugin_common::mujoco_plugin_common
  ${std_msgs_TARGETS}
)

# Advertise the hardware to ros2_control's pluginlib loader.
pluginlib_export_plugin_description_file(hardware_interface mujoco_system_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)
install(FILES mujoco_system_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# Opt in to being discovered and loaded as a MuJoCo engine plugin.
ament_index_register_resource("mujoco_engine_plugin")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # The plugins keep their own brace style rather than uncrustify's
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
